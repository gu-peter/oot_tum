#!/usr/bin/env python3
#
# Copyright 2026 Ettus Research, a National Instruments Brand
#
# SPDX-License-Identifier: GPL-3.0-or-later
#
"""Hardware re-acquisition test for the unlock-on-miss Timing Track.

Exact scenario: TX sends 1 frame, then GAP_SAMPS samples of garbage (the RF
noise floor between two sample-timed replay plays), then frame 2 -- all seen
by the receiver in ONE continuous capture with NO re-arm/reset in between.

  Host dibits -> ofdm_tx -> replay0 RECORD (1 frame in DRAM)
  play #1 at t0, play #2 at t0 + (61264 + GAP_SAMPS)/491.52e6  (timed, exact)
  radio TX -> [RF A:0 cable] -> radio RX -> ofdm_rx -> host dibits

The gap is deliberately NOT a multiple of the 61264-sample frame, so with the
old sticky-lock core the second frame is rejected (1 peak, frame 2 garbage).
With the unlock-on-miss core the tracker frees itself after one empty
acceptance window and re-locks: expect exactly 2 sync peaks and BOTH frames
bit-exact. Mirrors the burst-gap tests in runIntroOFDMSL.m and the RX-block
testbench.

Usage:
    UHD_MODULE_PATH=<dir with only librfnoc-oot_tum.so> \
        python3 txrx_gap_reacq.py [--gap-samps=12345] [--tx-ant=..] [--rx-ant=..]
"""

import os
import sys
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl, OfdmRxSlBlockControl

import transceiver_rx as base
from txrx_replay_cycle import arg, pack_frame_words
try:  # the continuous-flow rewrite of txrx_replay_cycle no longer exports these
    from txrx_replay_cycle import GUARD, MIN_FLUSH
except ImportError:
    GUARD = 8192        # capture lead-in (>= wrapper warm-up 5120 + sync fill)
    MIN_FLUSH = 61264   # one frame: clocks the input-clocked core's tail out

FREQ = 1.72e9
TX_GAIN = 15
RX_GAIN = 25


def main():
    gap_samps = arg("gap-samps", 1234567, int)
    tx_ant = arg("tx-ant")
    rx_ant = arg("rx-ant")

    golden = base.load_dibits(base.PAYLOAD_HEX)[:base.NUM_TX_SAMPS]
    gbits = base.dibits_to_bits(golden)
    frame_samps = base.NUM_RX_SAMPS          # 61264
    wave_bytes = frame_samps * 4
    cap_samps = GUARD + frame_samps + gap_samps + frame_samps + MIN_FLUSH
    # 2 frames of payload; the core's packer keeps the last (2*29700)%16 = 8
    # dibits, so expect floor words.
    exp_words = (2 * base.NUM_TX_SAMPS) // base.DIBITS_PER_WORD
    print(f"Gap test: frame ({frame_samps} samps) + {gap_samps} garbage samps "
          f"({gap_samps / base.RATE * 1e6:.2f} us RF noise) + frame; "
          f"capture {cap_samps} samps, expect {exp_words} payload words, 2 peaks")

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
    # Full static paths: tick rate to replay (timed plays) + stream commands
    # to the radio (see txrx_replay_cycle.py).
    uhd.rfnoc.connect_through_blocks(
        graph, ofdm_tx.get_unique_id(), 0, radio.get_unique_id(), 0)
    uhd.rfnoc.connect_through_blocks(
        graph, radio.get_unique_id(), 0, ofdm_rx.get_unique_id(), 0)
    graph.connect(ofdm_rx.get_unique_id(), 0, rx_streamer, 0)
    graph.commit()

    radio.set_rate(base.RATE)
    radio.set_properties(f"spp={base.SPP_RX}", 0)
    radio.set_tx_frequency(FREQ, 0)
    radio.set_rx_frequency(FREQ, 0)
    radio.set_tx_gain(TX_GAIN, 0)
    radio.set_rx_gain(RX_GAIN, 0)
    if tx_ant:
        radio.set_tx_antenna(tx_ant, 0)
    if rx_ant:
        radio.set_rx_antenna(rx_ant, 0)
    dig_lb = os.environ.get("DIGITAL_LOOPBACK", "0") != "0"
    radio.poke32(0x1000, 1 if dig_lb else 0)
    print(f"RF: {FREQ/1e9:.3f} GHz, TX {TX_GAIN} dB, RX {RX_GAIN} dB; "
          f"digital loopback {'ON' if dig_lb else 'OFF'}")

    # ---------------- Phase 1: modulate + record 1 frame into DRAM ----------
    replay.record(0, wave_bytes, 0)
    time.sleep(0.1)
    if hasattr(ofdm_tx, "set_enable"):
        ofdm_tx.set_enable(True)
    else:
        ofdm_tx.poke32(1 * 4, 1)
    md = uhd.types.TXMetadata()
    md.start_of_burst = True
    md.end_of_burst = True
    md.has_time_spec = False
    words = pack_frame_words(golden)
    n = tx_streamer.send(words.reshape(1, -1), md, timeout=10.0)
    print(f"Sent {n}/{len(words)} payload words to ofdm_tx")
    t_end = time.monotonic() + 10.0
    full = 0
    while time.monotonic() < t_end:
        full = replay.get_record_fullness(0)
        if full >= wave_bytes:
            break
        time.sleep(0.05)
    print(f"Replay record fullness: {full}/{wave_bytes} bytes "
          f"({'OK' if full >= wave_bytes else 'INCOMPLETE'})")
    if full < wave_bytes:
        sys.exit(1)

    # ---------------- Phase 2: one capture, two plays GAP apart -------------
    # NO re-arm: start stays 1 the whole time. The core itself must unlock
    # after frame 1 and re-acquire frame 2.
    ofdm_rx.set_freq_correction_en(True)
    ofdm_rx.set_start(True)
    pk0 = ofdm_rx.get_peak_count()

    t0 = radio.get_time_now() + uhd.types.TimeSpec(0.1)
    lead = GUARD / base.RATE
    t1 = t0 + uhd.types.TimeSpec((frame_samps + gap_samps) / base.RATE)

    # The RX burst FIFO absorbs the 491.52 -> 250 MS/s rate mismatch, so ONE
    # continuous capture may hold at most 131072/(1-250/491.52) ~= 266,700
    # samples (~542 us). Beyond that the radio overflows ('O') and drops
    # samples for the REST of the window -- frame 2 arrives torn and never
    # locks. For long gaps, split the capture into two timed windows:
    #   A: frame 1 + tail. The tracker's empty acceptance window closes
    #      ~4.5k samples after frame 1 ends (one frame period after the
    #      preamble peak), so a 16k tail of streamed garbage is plenty for
    #      the unlock-on-miss to fire, exactly as it would mid-gap.
    #   B: noise lead + frame 2 + full flush (also finishes clocking out
    #      frame 1's payload -- the core is input-clocked).
    # The uncaptured middle of the gap never reaches the input-clocked core
    # (it freezes between windows, gaps are invisible to it), so the tracker
    # state at frame 2 is identical to the fully-streamed case.
    # SSR-2 core (2 samples/clock, drain 500 MS/s >= radio rate): the budget no
    # longer applies -- override with SINGLE_WINDOW_MAX=<samps> in the env to
    # capture arbitrarily long windows in one piece. Default keeps the scalar
    # -core split behavior.
    SINGLE_WINDOW_MAX = int(os.environ.get("SINGLE_WINDOW_MAX", 240_000))
    if cap_samps <= SINGLE_WINDOW_MAX:
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
        cmd.num_samps = cap_samps
        cmd.stream_now = False
        cmd.time_spec = t0 - uhd.types.TimeSpec(lead)
        rx_streamer.issue_stream_cmd(cmd)
    else:
        win_a = GUARD + frame_samps + 16384
        win_b = GUARD + frame_samps + MIN_FLUSH
        print(f"Gap exceeds the one-window burst-FIFO budget "
              f"({cap_samps} > {SINGLE_WINDOW_MAX}): splitting capture into "
              f"window A {win_a} samps (frame 1 + unlock tail) and "
              f"window B {win_b} samps (frame 2), both timed")
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
        cmd.num_samps = win_a
        cmd.stream_now = False
        cmd.time_spec = t0 - uhd.types.TimeSpec(lead)
        rx_streamer.issue_stream_cmd(cmd)
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
        cmd.num_samps = win_b
        cmd.stream_now = False
        cmd.time_spec = t1 - uhd.types.TimeSpec(lead)
        rx_streamer.issue_stream_cmd(cmd)

    replay.config_play(0, wave_bytes, 0)
    replay.play(0, wave_bytes, 0, t0, False)
    replay.config_play(0, wave_bytes, 0)
    replay.play(0, wave_bytes, 0, t1, False)

    rx_md = uhd.types.RXMetadata()
    buf = np.zeros((1, exp_words), dtype=np.uint32)
    b = 0
    idle = 0
    while b < exp_words and idle < 5:
        n = rx_streamer.recv(buf[:, b:], rx_md, timeout=0.6)
        if n == 0:
            idle += 1
            continue
        idle = 0
        b += n
    peaks = ofdm_rx.get_peak_count() - pk0
    print(f"Captured {b}/{exp_words} payload words; sync peaks {peaks} (expect 2); "
          f"PL_OVERFLOW={ofdm_rx.peek32(0x1C)}")
    np.save(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         "txrx_gap_raw.npy"), buf[0, :b])

    # ---------------- Score both frames (independent QPSK ambiguity) --------
    dib = base.unpack_words_to_dibits(buf[0, :b])
    bst = base.align_and_score(dib[:2 * base.NUM_TX_SAMPS],
                               golden if len(dib) >= base.NUM_TX_SAMPS + 16
                               else golden[:max(0, len(dib) - 16)])
    if bst is None:
        print(f"FAIL: could not align frame 1 (peaks={peaks})")
        sys.exit(1)
    off = bst[0]
    results = []
    for f in range(2):
        seg = dib[off + f * base.NUM_TX_SAMPS:
                  off + (f + 1) * base.NUM_TX_SAMPS]
        n_cmp = len(seg)
        if n_cmp < base.NUM_TX_SAMPS - 16:
            results.append((-1, n_cmp))
            continue
        # Each lock has its own QPSK phase reference: resolve xor/swap per
        # frame, then count errors.
        best = None
        for xc in range(4):
            for sw in (False, True):
                e = int(np.count_nonzero(
                    base.dibits_to_bits(base.transform_dibits(seg, xc, sw))
                    != gbits[:2 * n_cmp]))
                if best is None or e < best:
                    best = e
        results.append((best, n_cmp))
    for f, (e, n_cmp) in enumerate(results):
        print(f"frame {f + 1}: " +
              (f"{e}/{2 * n_cmp} bit errors" if e >= 0
               else f"MISSING (only {n_cmp} dibits captured)"))

    ok = (peaks == 2 and all(e == 0 for e, _ in results)
          and all(n_cmp >= base.NUM_TX_SAMPS - 16 for _, n_cmp in results))
    print(("PASS" if ok else "FAIL") +
          f": re-acquisition after {gap_samps}-sample off-grid garbage gap, "
          f"no re-arm/reset between frames")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
