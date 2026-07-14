#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""CHEAP pre-test for the single-box two-radio idea (TX on RF A / radio0, RX on RF B
/ radio1) BEFORE committing to a 2-3 h FPGA rebuild.

Question it answers: when the host continuously drains RX from a DIFFERENT radio block
(radio1) than the one ofdm_tx feeds (radio0), does ofdm_tx still get starved (TX
underflows) the way it does when TX+RX share radio0?

  * LOW underflows while draining radio1  -> the contention is per-radio-block, so
    rebuilding the image with ofdm_rx <- radio1 WILL fix it (worth the rebuild).
  * HIGH underflows (~80/s, same as shared-radio0)  -> contention is at the crossbar /
    flow-control level, independent of which radio -> the rebuild will NOT help.

It uses the CURRENTLY FLASHED txrx image unchanged: ofdm_tx -> radio0 (in-FPGA loop),
and a RAW sc16 rx_streamer on radio1.0 (which the image wires to a host EP). No OFDM
demod on the radio1 path -- we only need to generate the RX-to-host drain traffic.

Underflows are counted programmatically from the TX async message queue (no stderr
scraping). Run two phases and compare:
    PHASE 1 (10 s): TX loop only, radio1 drain OFF
    PHASE 2 (10 s): TX loop + radio1 continuous drain ON

Run env (BUILD-tree artifacts; the /usr/local install is stale):
    cd /home/peter/git/oot_tum/rfnoc-oot_tum
    PYTHONPATH=$PWD/build/python:/usr/lib/python3/dist-packages \
    UHD_MODULE_PATH=$PWD/build/lib/librfnoc-oot_tum.so \
    /usr/bin/python3 pretest_radio_split.py
"""
import threading
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl

DEVICE_ARGS = ("addr=10.157.161.243, master_clock_rate=250e6, "
               "num_recv_frames=4096, recv_frame_size=1472, recv_buff_size=50000000, "
               "num_send_frames=4096, send_frame_size=8000, send_buff_size=50000000")
RATE = 250e6
FREQ = 1.5e9

NUM_TX_SAMPS = 4560
DIBITS_PER_WORD = 16
WORDS_PER_FRAME = (NUM_TX_SAMPS + DIBITS_PER_WORD - 1) // DIBITS_PER_WORD  # 285
SPP = 1024
FEED_FRAMES = 32
PHASE_SEC = 10.0
DRAIN_FRAMES = 16   # raw radio1 sc16 frames per recv()


def pack_dibits_to_words(payload):
    d = (np.asarray(payload).reshape(-1) & 3).astype(np.uint32)
    pad = (-len(d)) % DIBITS_PER_WORD
    d = np.concatenate([d, np.zeros(pad, dtype=np.uint32)])
    cols = d.reshape(-1, DIBITS_PER_WORD)
    w = np.zeros(cols.shape[0], dtype=np.uint32)
    for p in range(DIBITS_PER_WORD):
        w |= (cols[:, p] & 3) << (2 * p)
    return ((w & 0x0000FFFF) << 16) | ((w >> 16) & 0x0000FFFF)


def _drain_async(tx_streamer, md_async, uf):
    """Count all currently-pending TX underflow async events (non-blocking)."""
    n = 0
    while tx_streamer.recv_async_msg(md_async, 0.0):
        ec = md_async.event_code
        if uf is not None and ec == uf:
            n += 1
        elif "underflow" in str(ec).lower():
            n += 1
    return n


def measure_phase(label, tx_streamer, rx_streamer, drain, seconds):
    """SINGLE-THREAD measurement: interleave (optional) radio1 recv with TX async
    polling so neither starves the other (removes the cross-thread GIL/queue-drop
    artifact). Returns (underflows, rx_words, rx_overflows)."""
    md_async = uhd.types.TXAsyncMetadata()
    uf = getattr(uhd.types.TXMetadataEventCode, "underflow", None)
    md_rx = uhd.types.RXMetadata()
    buf = np.zeros((1, DRAIN_FRAMES * WORDS_PER_FRAME), dtype=np.uint32)
    if drain:
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
        cmd.stream_now = True
        rx_streamer.issue_stream_cmd(cmd)
    n_uf = n_words = n_ovf = 0
    t_end = time.time() + seconds
    while time.time() < t_end:
        if drain:
            try:
                n = rx_streamer.recv(buf, md_rx, timeout=0.05)
                if n > 0:
                    n_words += n
                if "overflow" in str(md_rx.error_code).lower():
                    n_ovf += 1
            except Exception:
                pass
        else:
            time.sleep(0.005)
        n_uf += _drain_async(tx_streamer, md_async, uf)  # poll right after each recv
    if drain:
        sm = getattr(uhd.types.StreamMode, "stop_cont", None)
        if sm is not None:
            try:
                rx_streamer.issue_stream_cmd(uhd.types.StreamCMD(sm))
            except Exception:
                pass
        time.sleep(0.1)
        n_uf += _drain_async(tx_streamer, md_async, uf)  # flush tail
    print(f"  {label}: {n_uf} underflows in {seconds:.0f}s = {n_uf/seconds:.1f}/s"
          + (f"  (drained {n_words} words, {n_ovf} ovf)" if drain else ""))
    return n_uf, n_words, n_ovf


def main():
    graph = uhd.rfnoc.RfnocGraph(DEVICE_ARGS)

    sa = uhd.usrp.StreamArgs("sc16", "sc16")
    sa.args = f"spp={SPP}"
    tx_streamer = graph.create_tx_streamer(1, sa)
    rx1 = graph.create_rx_streamer(1, sa)  # raw radio1.0 drain

    ofdm_tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    radio0 = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))
    radio1 = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#1"))

    graph.connect(tx_streamer, 0, ofdm_tx.get_unique_id(), 0)
    uhd.rfnoc.connect_through_blocks(
        graph, ofdm_tx.get_unique_id(), 0, radio0.get_unique_id(), 0)
    graph.connect(radio1.get_unique_id(), 0, rx1, 0)
    graph.commit()

    radio0.set_rate(RATE)
    radio1.set_rate(RATE)
    radio0.poke32(0x1000, 0)
    radio0.set_tx_frequency(FREQ, 0)
    radio1.set_rx_frequency(FREQ, 0)
    print(f"TX on radio0.0, raw RX drain on radio1.0 @ {RATE/1e6:.0f} Msps")

    # ---- start ofdm_tx in-FPGA loop (gap-free, no host feed after capture) ----
    one = pack_dibits_to_words(np.arange(NUM_TX_SAMPS) & 3).astype(np.uint32)
    data_in = np.tile(one, FEED_FRAMES).reshape(1, -1)
    ofdm_tx.set_enable(False)
    try:
        ofdm_tx.set_loop_enable(True)
    except AttributeError:
        print("ERROR: set_loop_enable missing -- wrong module (use build-tree)."); return

    feed_stop = threading.Event()

    def feed():
        md = uhd.types.TXMetadata()
        md.has_time_spec = False
        first = True
        while not feed_stop.is_set():
            md.start_of_burst = first
            md.end_of_burst = False
            try:
                tx_streamer.send(data_in, md, timeout=1.0)
            except Exception:
                break
            first = False
        # Cleanly close the host burst (match the validated LOOP_MODE ordering) so the
        # radio is not left waiting on an open burst (which underflows by itself).
        md.start_of_burst = False
        md.end_of_burst = True
        try:
            tx_streamer.send(data_in[:, :0], md, timeout=1.0)
        except Exception:
            pass

    ft = threading.Thread(target=feed, daemon=True)
    ft.start()
    t_end = time.time() + 3.0
    while time.time() < t_end and ofdm_tx.get_tx_payload_ready():
        time.sleep(0.001)
    time.sleep(0.05)
    feed_stop.set()           # feeder sends EOB on exit
    ft.join(timeout=2.0)
    ofdm_tx.set_enable(True)  # in-FPGA loop now drives radio0
    time.sleep(2.0)           # let startup transient settle BEFORE measuring
    print(f"ofdm_tx loop running (enable={int(ofdm_tx.get_enable())}); settled 2s")

    # A/B/C/B/A to establish CAUSALITY (single-thread, artifact-free):
    print("\nPHASE A: TX loop only, radio1 drain OFF")
    a = measure_phase("A(off)", tx_streamer, rx1, False, PHASE_SEC)[0]
    print("PHASE B: TX loop + radio1 continuous drain ON")
    b = measure_phase("B(on) ", tx_streamer, rx1, True, PHASE_SEC)[0]
    print("PHASE C: TX loop only, radio1 drain OFF again")
    c = measure_phase("C(off)", tx_streamer, rx1, False, PHASE_SEC)[0]
    print("PHASE D: TX loop + radio1 drain ON again")
    d = measure_phase("D(on) ", tx_streamer, rx1, True, PHASE_SEC)[0]

    print(f"\nA(off)={a/PHASE_SEC:.1f}/s  B(on)={b/PHASE_SEC:.1f}/s  "
          f"C(off)={c/PHASE_SEC:.1f}/s  D(on)={d/PHASE_SEC:.1f}/s")
    print("OFF phases high + ON phases low (repeatable) -> draining radio1 genuinely "
          "helps radio0 TX -> the TX(radio0)/RX(radio1) split WILL help.")

    ofdm_tx.set_enable(False)
    try:
        ofdm_tx.set_loop_enable(False)
    except AttributeError:
        pass


if __name__ == "__main__":
    main()
