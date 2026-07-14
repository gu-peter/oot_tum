#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Timing-free diagnostic for the txrx_a0 image.

Record a few frames from ofdm_tx into DRAM, turn on the radio DIGITAL loopback,
then play the DRAM buffer CONTINUOUSLY (repeat=True) while streaming RX
continuously. No timed bursts -- purely: is the replay->radio->ofdm_rx chain
producing sync peaks at all? Reports the ofdm_rx peak_count delta.
"""
import os
import sys
import time
import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl, OfdmRxSlBlockControl
import ofdm_stream_utils as base
import txrx_replay_cycle as tr

N_REP = 3


def main():
    golden = base.load_dibits(base.PAYLOAD_HEX)[:base.NUM_TX_SAMPS]
    wave_samps = N_REP * base.NUM_RX_SAMPS
    wave_bytes = wave_samps * 4

    graph = uhd.rfnoc.RfnocGraph(base.DEVICE_ARGS)
    sa = uhd.usrp.StreamArgs("sc16", "sc16")
    sa.args = f"spp={base.SPP_TX}"
    tx_streamer = graph.create_tx_streamer(1, sa)
    sa2 = uhd.usrp.StreamArgs("sc16", "sc16")
    sa2.args = f"spp={base.SPP_RX}"
    rx_streamer = graph.create_rx_streamer(1, sa2)

    ofdm_tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    ofdm_rx = OfdmRxSlBlockControl(graph.get_block("0/Ofdm_rx_sl#0"))
    replay = uhd.rfnoc.ReplayBlockControl(graph.get_block("0/Replay#0"))
    radio = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))

    graph.connect(tx_streamer, 0, ofdm_tx.get_unique_id(), 0)
    uhd.rfnoc.connect_through_blocks(
        graph, radio.get_unique_id(), 0, ofdm_rx.get_unique_id(), 0)
    graph.connect(ofdm_rx.get_unique_id(), 0, rx_streamer, 0)
    graph.commit()

    radio.set_rate(base.RATE)
    radio.set_properties(f"spp={base.SPP_RX}", 0)
    dig = os.environ.get("DIGITAL_LOOPBACK", "1") != "0"
    if not dig:
        radio.set_tx_frequency(tr.FREQ, 0)
        radio.set_rx_frequency(tr.FREQ, 0)
        radio.set_tx_gain(tr.TX_GAIN, 0)
        radio.set_rx_gain(tr.RX_GAIN, 0)
    radio.poke32(0x1000, 1 if dig else 0)
    print(f"digital loopback {'ON' if dig else 'OFF'}; "
          f"tx ant {radio.get_tx_antenna(0)} rx ant {radio.get_rx_antenna(0)}")

    # ---- record N_REP frames from ofdm_tx ----
    replay.record(0, wave_bytes, 0)
    time.sleep(0.1)
    ofdm_tx.set_enable(True)
    print(f"ofdm_tx enable readback: {ofdm_tx.get_enable()} "
          f"payload_ready: {ofdm_tx.get_tx_payload_ready()}")
    words = np.concatenate([tr.pack_frame_words(golden) for _ in range(N_REP)])
    md = uhd.types.TXMetadata()
    md.start_of_burst = True
    md.end_of_burst = True
    md.has_time_spec = False
    n = tx_streamer.send(words.reshape(1, -1), md, timeout=10.0)
    t_end = time.monotonic() + 5.0
    full = 0
    while time.monotonic() < t_end:
        full = replay.get_record_fullness(0)
        if full >= wave_bytes:
            break
        time.sleep(0.05)
    print(f"Sent {n} words; record fullness {full}/{wave_bytes}")
    if full < wave_bytes:
        print("FAIL: record incomplete")
        sys.exit(1)

    # ---- continuous play (repeat) + continuous RX ----
    ofdm_rx.set_freq_correction_en(True)
    ofdm_rx.set_start(True)
    peak0 = ofdm_rx.get_peak_count()

    replay.config_play(0, wave_bytes, 0)
    replay.play(0, wave_bytes, 0, uhd.types.TimeSpec(0.0), True)  # repeat=True, now
    print("Started continuous replay playback (repeat=True)")
    for k in range(6):
        time.sleep(0.25)
        try:
            pos = replay.get_play_position(0)
        except Exception as e:
            pos = f"err:{e}"
        print(f"  play_position[{k}] = {pos} (bytes)")

    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
    cmd.stream_now = True
    rx_streamer.issue_stream_cmd(cmd)

    raw = np.zeros((1, 200000), dtype=np.uint32)
    rx_md = uhd.types.RXMetadata()
    got = 0
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and got < raw.shape[1] - base.SPP_RX:
        m = rx_streamer.recv(raw[:, got:got + base.SPP_RX], rx_md, timeout=0.5)
        got += m

    stop = uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont)
    stop.stream_now = True
    rx_streamer.issue_stream_cmd(stop)
    replay.stop(0)
    time.sleep(0.2)
    # drain
    try:
        while rx_streamer.recv(raw[:, :base.SPP_RX], rx_md, timeout=0.2) > 0:
            pass
    except Exception:
        pass

    peaks = ofdm_rx.get_peak_count() - peak0
    print(f"Captured {got} payload words in 3 s; sync peaks {peaks}; "
          f"PL_OVERFLOW={ofdm_rx.peek32(0x1C)}")
    print(f"peakInfo: corr={ofdm_rx.get_peak_correlation()} "
          f"thr={ofdm_rx.get_peak_threshold()} "
          f"tOff={ofdm_rx.get_peak_toffset()} fOff={ofdm_rx.get_peak_foffset()}")
    if got > 0:
        dib = base.unpack_words_to_dibits(raw[0, :got])
        best = base.align_and_score(dib[:3 * base.NUM_TX_SAMPS], golden)
        if best:
            off, xor_c, swap, err, nb = best
            print(f"best align off={off} xor={xor_c} swap={swap} "
                  f"BER={err}/{nb}={err/nb:.2e}")


if __name__ == "__main__":
    main()
