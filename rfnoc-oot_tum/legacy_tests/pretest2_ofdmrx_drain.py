#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Decisive test: is the TX-underflow cascade caused by ofdm_rx being in the RX path,
or merely by a too-slow host drain (RollingCapture copy/concat)?

Config: ofdm_tx in-FPGA loop -> radio0 (RF A). radio1 (RF B) -> ofdm_rx -> ep2 -> host.
We arm ofdm_rx and drain ep2 with the LEANEST possible loop (preallocated buffer,
tight recv, NO per-iter copy/concat/BER), exactly like the raw pre-test that produced
~0 TX underflows. Then count GROUND-TRUTH 'U' (TX underflow) from stderr.

  * --drain off (TX loop only, ofdm_rx idle): baseline
  * --drain on  (TX loop + lean ofdm_rx drain): the real question

If U stays ~0 with the lean drain -> the cascade was the slow RollingCapture, fixable
in the host (single device CAN work). If U floods (~80/s) like RollingCapture ->
ofdm_rx in the path fundamentally congests the shared crossbar -> single-device wall.

Run (count U): ... 2>err.txt ; tr -cd U <err.txt | wc -c
"""
import sys
import threading
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl, OfdmRxSlBlockControl

DEVICE_ARGS = ("addr=10.157.161.243, master_clock_rate=250e6, "
               "num_recv_frames=4096, recv_frame_size=1472, recv_buff_size=50000000, "
               "num_send_frames=4096, send_frame_size=8000, send_buff_size=50000000")
RATE = 250e6
FREQ = 1.5e9
NUM_TX_SAMPS = 4560
DIBITS_PER_WORD = 16
WORDS_PER_FRAME = NUM_TX_SAMPS // DIBITS_PER_WORD  # 285
SPP = 1024
FEED_FRAMES = 32
DRAIN_FRAMES = 64          # big recv chunk -> few Python turns
RUN_SEC = 10.0


def pack(payload):
    d = (np.asarray(payload).reshape(-1) & 3).astype(np.uint32)
    cols = d.reshape(-1, DIBITS_PER_WORD)
    w = np.zeros(cols.shape[0], dtype=np.uint32)
    for p in range(DIBITS_PER_WORD):
        w |= (cols[:, p] & 3) << (2 * p)
    return ((w & 0x0000FFFF) << 16) | ((w >> 16) & 0x0000FFFF)


def main():
    drain = "--drain" in sys.argv
    graph = uhd.rfnoc.RfnocGraph(DEVICE_ARGS)
    sa = uhd.usrp.StreamArgs("sc16", "sc16")
    sa.args = f"spp={SPP}"
    tx_streamer = graph.create_tx_streamer(1, sa)
    rx_streamer = graph.create_rx_streamer(1, sa)

    ofdm_tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    ofdm_rx = OfdmRxSlBlockControl(graph.get_block("0/Ofdm_rx_sl#0"))
    radio0 = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))
    radio1 = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#1"))

    graph.connect(tx_streamer, 0, ofdm_tx.get_unique_id(), 0)
    uhd.rfnoc.connect_through_blocks(graph, ofdm_tx.get_unique_id(), 0,
                                     radio0.get_unique_id(), 0)
    uhd.rfnoc.connect_through_blocks(graph, radio1.get_unique_id(), 0,
                                     ofdm_rx.get_unique_id(), 0)
    graph.connect(ofdm_rx.get_unique_id(), 0, rx_streamer, 0)
    graph.commit()

    radio0.set_rate(RATE); radio1.set_rate(RATE)
    radio0.poke32(0x1000, 0)
    radio0.set_tx_frequency(FREQ, 0); radio1.set_rx_frequency(FREQ, 0)
    print(f"drain={'ON' if drain else 'OFF'}; ofdm_rx {'armed+drained' if drain else 'idle'}")

    # start ofdm_tx loop
    one = pack(np.arange(NUM_TX_SAMPS) & 3).astype(np.uint32)
    data_in = np.tile(one, FEED_FRAMES).reshape(1, -1)
    ofdm_tx.set_enable(False)
    ofdm_tx.set_loop_enable(True)
    fstop = threading.Event()

    def feed():
        md = uhd.types.TXMetadata(); first = True
        while not fstop.is_set():
            md.start_of_burst = first; md.end_of_burst = False
            try:
                tx_streamer.send(data_in, md, timeout=1.0)
            except Exception:
                break
            first = False
        md.start_of_burst = False; md.end_of_burst = True
        try:
            tx_streamer.send(data_in[:, :0], md, timeout=1.0)
        except Exception:
            pass
    ft = threading.Thread(target=feed, daemon=True); ft.start()
    t_end = time.time() + 3.0
    while time.time() < t_end and ofdm_tx.get_tx_payload_ready():
        time.sleep(0.001)
    time.sleep(0.05); fstop.set(); ft.join(timeout=2.0)
    ofdm_tx.set_enable(True)
    time.sleep(1.0)

    if drain:
        ofdm_rx.set_freq_correction_en(True)
        ofdm_rx.set_start(True)
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
        cmd.stream_now = True
        rx_streamer.issue_stream_cmd(cmd)
        md = uhd.types.RXMetadata()
        buf = np.zeros((1, DRAIN_FRAMES * WORDS_PER_FRAME), dtype=np.uint32)
        ovf = 0; words = 0
        t0 = time.time()
        while time.time() - t0 < RUN_SEC:
            try:
                n = rx_streamer.recv(buf, md, timeout=0.1)   # LEAN: no copy/concat
            except Exception:
                continue
            if n > 0:
                words += n
            if "overflow" in str(md.error_code).lower():
                ovf += 1
        sm = getattr(uhd.types.StreamMode, "stop_cont", None)
        if sm is not None:
            rx_streamer.issue_stream_cmd(uhd.types.StreamCMD(sm))
        print(f"lean drain: {words} words, {ovf} overflows in {RUN_SEC:.0f}s")
    else:
        time.sleep(RUN_SEC)

    ofdm_tx.set_enable(False)
    ofdm_tx.set_loop_enable(False)
    ofdm_rx.set_start(False)
    print(f"peakInfo: count={ofdm_rx.get_peak_count()} "
          f"corr={ofdm_rx.get_peak_correlation()} thr={ofdm_rx.get_peak_threshold()}")


if __name__ == "__main__":
    main()
