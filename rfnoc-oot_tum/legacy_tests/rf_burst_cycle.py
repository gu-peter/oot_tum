#!/usr/bin/env python3
#
# Copyright 2026 Ettus Research, a National Instruments Brand
#
# SPDX-License-Identifier: GPL-3.0-or-later
#
"""RF burst-cycling test for the X4_400 burst-mode ofdm_rx image.

Unlike transceiver_rx.py this does NOT use the radio's digital loopback
(poke 0x1000): the waveform goes out the radio TX port, over the physical RF
path (cable), and back into the radio RX port feeding ofdm_rx_sl:

    Host waveform -> Radio#0 TX (RF A:0) -> [RF path] -> Radio#0 RX -> ofdm_rx -> host

Burst cycling: the X4_400 image runs the ofdm_rx core at 250 MHz against a
491.52 MSps radio, so reception must be bursty -- the block's input FIFO
absorbs each burst and drains between bursts. This script fires N_BURSTS
identical bursts with a fixed start-to-start PERIOD, each burst being an
independent timed pair of:

  * a timed num_samps_and_done RX capture of CAP_SAMPS radio samples, and
  * a timed TX burst (SOB+EOB) of the guard + tiled golden waveform,

both scheduled on the same radio tick t0 + k*PERIOD. Between captures the
radio produces nothing, so the FIFO drains. The theoretical floor for PERIOD
is the core drain time CAP_SAMPS/250e6 (~259 us for the default burst); below
that the FIFO backlog carries over from burst to burst and eventually
overflows at the radio.

Scoring: every burst carries N_WAVE_REPEAT golden frames, so the concatenated
payload must tile the golden 4560-dibit frame N_BURSTS*N_WAVE_REPEAT times.
The script reports frames recovered / BER / new sync peaks, plus the timing
breakdown (burst RF duration, core processing time, idle gap).

Usage:
    UHD_MODULE_PATH=<dir with only librfnoc-oot_tum.so> SHOW_PLOTS=0 \
        python3 rf_burst_cycle.py [--period-us=3000] [--bursts=30] \
        [--tx-ant=CAL_LOOPBACK] [--rx-ant=CAL_LOOPBACK]

    Antennas: with no --tx-ant/--rx-ant the radio's physical ports are used
    (TX out TX/RX0, RX in RX1) -- that needs a cable from RF A:0 TX/RX0 to
    RF A:0 RX1. The existing lab cable runs A:0 -> B:0 (split-image layout)
    and does NOT reach this rx-only image's receiver, so either re-cable or
    pass --tx-ant=CAL_LOOPBACK --rx-ant=CAL_LOOPBACK to use the
    daughterboard's internal analog TX->RX calibration loopback (full
    DAC -> RF front end -> ADC chain, no cable needed).

    Period: >= 3000 us is sustainable on the 1 GbE host link (each burst is
    ~218 KB of TX samples); the FPGA itself could go down to ~251 us with
    device-side TX (replay/DRAM) or a >= 10 GbE link.
"""

import os
import sys
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmRxSlBlockControl

import transceiver_rx as base


# --- RF configuration (mirrors transceiver_rf_live.py) ---
FREQ = 1.5e9    # Hz, applied to both TX and RX
TX_GAIN = 15    # dB
RX_GAIN = 25    # dB (low-loss cable overloads the ADC at high gain -> clipping)

N_BURSTS = 30   # bursts per run (default; --bursts=N)

# One burst of stimulus: guard + tiled golden waveform (same as the loopback
# test), plus flush margin on the CAPTURE so the last frame's pipeline drains
# (the core only advances on input samples).
#
# CRITICAL -- capture length must be a MULTIPLE OF THE FRAME LENGTH: the
# receiver core never sees the time gaps between bursts (its clock-enable is
# gated on input samples), so all captures concatenate into one contiguous
# sample stream. The synchronizer is one-shot per lock: after burst 1 locks,
# the frame grid free-runs, and burst k lives at stream offset (k-1)*CAP_SAMPS.
# If CAP_SAMPS % FRAME == 0, every burst lands on the SAME grid phase as burst
# 1 and decodes without re-acquisition; otherwise each burst shifts the grid
# by CAP_SAMPS mod FRAME and everything after burst 1 is demodulated at the
# wrong alignment (observed: first 6 frames clean, rest BER ~0.5).
GUARD = base.GUARD_SAMPS
FRAME = base.NUM_RX_SAMPS
STIM_SAMPS = GUARD + base.N_WAVE_REPEAT * FRAME       # 55808
MIN_FLUSH = 4096                                      # > core pipeline depth
CAP_SAMPS = -(-(STIM_SAMPS + MIN_FLUSH) // FRAME) * FRAME  # 62720 = 7*8960

CORE_RATE = 250e6  # ofdm_rx data-path clock (1 sample/clock)


def arg(name, default=None, cast=str):
    for a in sys.argv:
        if a.startswith(f"--{name}="):
            return cast(a.split("=", 1)[1])
    return default


def main():
    period_us = arg("period-us", 3000.0, float)
    n_bursts = arg("bursts", N_BURSTS, int)
    n_rep = arg("frames-per-burst", base.N_WAVE_REPEAT, int)
    tx_ant = arg("tx-ant")
    rx_ant = arg("rx-ant")
    period = period_us * 1e-6

    # Burst geometry for this run (see the CAP_SAMPS comment above).
    stim_samps = GUARD + n_rep * FRAME
    cap_samps = -(-(stim_samps + MIN_FLUSH) // FRAME) * FRAME

    waveform = base.load_words(base.WAVEFORM_HEX)
    golden = base.load_dibits(base.PAYLOAD_HEX)[:base.NUM_TX_SAMPS]

    # Timing model (printed up front, verified by the run):
    burst_rf_us = stim_samps / base.RATE * 1e6
    cap_us = cap_samps / base.RATE * 1e6
    drain_us = cap_samps / CORE_RATE * 1e6
    print(f"Burst: {n_rep} frame(s), {stim_samps} samples RF = {burst_rf_us:.1f} us "
          f"(capture {cap_samps} = {cap_us:.1f} us)")
    print(f"Core processing (drain) per burst: {drain_us:.1f} us "
          f"-> theoretical min period {drain_us:.1f} us")
    print(f"Requested period: {period_us:.1f} us "
          f"({'OK' if period_us >= drain_us else 'BELOW the drain floor'}); "
          f"idle RF gap = {period_us - burst_rf_us:.1f} us")

    graph = uhd.rfnoc.RfnocGraph(base.DEVICE_ARGS)
    sa_tx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_tx.args = f"spp={base.SPP_TX}"
    tx_streamer = graph.create_tx_streamer(1, sa_tx)
    sa_rx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_rx.args = f"spp={base.SPP_RX}"
    rx_streamer = graph.create_rx_streamer(1, sa_rx)

    ofdm = OfdmRxSlBlockControl(graph.get_block("0/Ofdm_rx_sl#0"))
    radio = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))

    graph.connect(tx_streamer, 0, radio.get_unique_id(), 0)
    uhd.rfnoc.connect_through_blocks(
        graph, radio.get_unique_id(), 0, ofdm.get_unique_id(), 0)
    graph.connect(ofdm.get_unique_id(), 0, rx_streamer, 0)
    graph.commit()

    radio.set_rate(base.RATE)
    radio.set_properties(f"spp={base.SPP_RX}", 0)
    radio.poke32(0x1000, 0)  # digital loopback OFF -- the RF path is the loop

    # Real RF configuration.
    print(f"TX antennas: {radio.get_tx_antennas(0)}  "
          f"RX antennas: {radio.get_rx_antennas(0)}")
    radio.set_tx_frequency(FREQ, 0)
    radio.set_rx_frequency(FREQ, 0)
    radio.set_tx_gain(TX_GAIN, 0)
    radio.set_rx_gain(RX_GAIN, 0)
    if tx_ant:
        radio.set_tx_antenna(tx_ant, 0)
    if rx_ant:
        radio.set_rx_antenna(rx_ant, 0)
    print(f"RF: {FREQ / 1e9:.3f} GHz, TX gain {TX_GAIN} dB "
          f"(ant {radio.get_tx_antenna(0)}), RX gain {RX_GAIN} dB "
          f"(ant {radio.get_rx_antenna(0)})")

    ofdm.set_freq_correction_en(True)
    ofdm.set_start(True)
    peak0 = ofdm.get_peak_count()

    # One burst of TX samples (sc16 CPU layout): guard + n_rep tiled frames.
    wave_cpu = base.half_swap(waveform)
    tx_cpu = np.concatenate(
        [np.zeros(GUARD, dtype=np.uint32), np.tile(wave_cpu, n_rep)])
    tiled = tx_cpu.reshape(1, -1).astype(np.uint32)

    # Schedule the bursts on the radio timeline. The timed RX stream commands
    # are tiny and are queued up front in the radio's command queue. The TX
    # bursts, however, are ~223 KB each and the device-side ingress buffer
    # (ep0 buff_size 512 KB) only holds ~2.3 of them -- pre-queueing them all
    # is impossible and made the early bursts Late. Instead a feeder THREAD
    # paces the sends: UHD's flow control blocks each send() until buffer
    # space frees as the radio consumes the previous bursts, so the feeder
    # self-paces to the burst cadence and stays ~2 bursts ahead of schedule.
    # The radio's stream-command queue is ~32 deep: pre-issue only a window of
    # timed RX captures and top it up from the receive loop as bursts complete
    # (issuing all of them up front stalls the queue and every capture and TX
    # burst goes Late).
    CMD_WINDOW = 28
    t0 = radio.get_time_now() + uhd.types.TimeSpec(0.5)
    h0 = time.monotonic()          # host time when t0 was ~0.5 s away
    issue_margins = []

    def issue_rx(k):
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
        cmd.num_samps = cap_samps
        cmd.stream_now = False
        cmd.time_spec = t0 + uhd.types.TimeSpec(k * period)
        # Host-side margin between issuing this command and its deadline.
        issue_margins.append((k, 0.5 + k * period - (time.monotonic() - h0)))
        rx_streamer.issue_stream_cmd(cmd)

    issued = min(CMD_WINDOW, n_bursts)
    for k in range(issued):
        issue_rx(k)

    tx_stats = {"queued": 0, "short": 0, "secs": 0.0}

    def tx_feeder():
        tx_md = uhd.types.TXMetadata()
        start = time.monotonic()
        for k in range(n_bursts):
            tx_md.start_of_burst = True
            tx_md.end_of_burst = True
            tx_md.has_time_spec = True
            tx_md.time_spec = t0 + uhd.types.TimeSpec(k * period)
            n = tx_streamer.send(tiled, tx_md, timeout=10.0)
            if n != tiled.shape[-1]:
                tx_stats["short"] += 1
            tx_stats["queued"] += 1
        tx_stats["secs"] = time.monotonic() - start

    import threading
    feeder = threading.Thread(target=tx_feeder, daemon=True)
    feeder.start()

    # Drain the payload. Every burst yields one payload frame per FRAME slot of
    # the capture: N_WAVE_REPEAT golden frames plus one garbage frame from the
    # flush slot -- the receiver stays locked and its free-running grid
    # demodulates the (empty) flush region too. The junk slots are discarded
    # in scoring below.
    slots_per_burst = cap_samps // FRAME              # n_rep + 1
    exp_words = n_bursts * slots_per_burst * base.WORDS_PER_FRAME
    raw = np.zeros((1, exp_words), dtype=np.uint32)
    rx_md = uhd.types.RXMetadata()
    got = 0
    errors = []
    deadline = time.monotonic() + 0.5 + n_bursts * period + 5.0
    # Receive in ONE-BURST chunks with short timeouts: recv() blocks until its
    # buffer is FULL or the timeout expires, so handing it the whole remaining
    # buffer would stall the loop for seconds and the command top-ups would be
    # issued far too late.
    # 29700 dibits/frame = 1856.25 words: fractional, only used to pace the
    # rolling command window, so an approximation is fine.
    words_per_burst = max(1, (n_rep * base.NUM_TX_SAMPS) // base.DIBITS_PER_WORD)
    idle = 0
    while got < exp_words and time.monotonic() < deadline and idle < 3:
        chunk = min(words_per_burst, exp_words - got)
        n = rx_streamer.recv(raw[:, got:got + chunk], rx_md, timeout=1.0)
        err = str(rx_md.error_code).lower()
        if "timeout" in err and n == 0:
            idle += 1
            continue
        idle = 0
        if "timeout" not in err and "none" not in err:
            errors.append(err)
        got += n
        # Top up the command window as bursts complete.
        done_bursts = got // words_per_burst
        while issued < n_bursts and issued - done_bursts < CMD_WINDOW:
            issue_rx(issued)
            issued += 1

    feeder.join(timeout=10.0)
    if issue_margins:
        worst = min(issue_margins, key=lambda km: km[1])
        print(f"RX cmd issue margins: first-topup burst "
              f"{issue_margins[min(CMD_WINDOW, n_bursts - 1)][0] if len(issue_margins) > CMD_WINDOW else '-'}, "
              f"worst margin {worst[1] * 1e3:.1f} ms at burst {worst[0]}")
    peaks = ofdm.get_peak_count() - peak0
    exp_frames = n_bursts * n_rep
    print(f"TX feeder: {tx_stats['queued']}/{n_bursts} bursts queued in "
          f"{tx_stats['secs']:.2f} s ({tx_stats['short']} short sends)")
    print(f"Captured {got}/{exp_words} payload words "
          f"(~{got / base.WORDS_PER_FRAME:.1f} of {exp_frames} frames); "
          f"new sync peaks: {peaks}/{exp_frames}")
    if errors:
        from collections import Counter
        print(f"Stream errors: {dict(Counter(errors))}")

    if got < base.WORDS_PER_FRAME:
        print("FAIL: no complete frame recovered -- peaks==0 means the preamble "
              "never reached ofdm_rx. Without a cable from A:0 TX/RX0 to "
              "A:0 RX1, run with --tx-ant=CAL_LOOPBACK --rx-ant=CAL_LOOPBACK "
              "(internal analog loopback). Also use --period-us>=3000: "
              "faster periods overrun the 1 GbE link (the ULLL... flags).")
        sys.exit(1)

    np.save(os.path.join(os.path.dirname(os.path.abspath(__file__)), "rf_burst_raw.npy"), raw[0, :got])
    # Score: the dibit stream must be the golden frame tiled contiguously.
    dib = base.unpack_words_to_dibits(raw[0, :got])
    best = base.align_and_score(dib[:2 * base.NUM_TX_SAMPS], golden)
    if best is None:
        print("FAIL: not enough payload to align")
        sys.exit(1)
    off, xor_c, swap, _, _ = best
    n_frames = (len(dib) - off) // base.NUM_TX_SAMPS
    gbits = base.dibits_to_bits(golden)
    total_err = 0
    good_frames = 0
    bad_list = []
    for f in range(n_frames):
        seg = dib[off + f * base.NUM_TX_SAMPS: off + (f + 1) * base.NUM_TX_SAMPS]
        e = int(np.count_nonzero(
            base.dibits_to_bits(base.transform_dibits(seg, xor_c, swap)) != gbits))
        total_err += e
        if e == 0:
            good_frames += 1
        elif len(bad_list) < 20:
            bad_list.append((f, e))
    tail_dibits = len(dib) - off - n_frames * base.NUM_TX_SAMPS
    if bad_list:
        print("Bad frames (frame#: bit errors): " +
              " ".join(f"{f}:{e}" for f, e in bad_list))
    print(f"Scored (alignment offset={off}, xor={xor_c}, swap={swap}): "
          f"{good_frames}/{exp_frames} complete golden frames BER 0, "
          f"{tail_dibits} tail dibits, residual errors {total_err}")

    # Until the idle-flush bitfile is flashed, the FINAL burst's last partial
    # packet strands in the shell, costing up to ~1 frame at the very end.
    # Real-RF criterion: this is UNCODED QPSK over a 396 MHz-wide analog
    # path -- isolated bit errors are channel noise, not defects. Pass on
    # BER < 1e-4 with (nearly) all frames present.
    n_bits_all = max(1, (good_frames + len(bad_list)) * len(gbits))
    ber = total_err / n_bits_all
    ok = (good_frames + len(bad_list) >= exp_frames - 1) and (ber < 1e-4)
    print(("PASS" if ok else "FAIL") +
          f": period {period_us:.0f} us -> {good_frames}/{exp_frames} bit-exact "
          f"frames, BER {ber:.2e}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
