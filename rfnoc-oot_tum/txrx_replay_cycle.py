#!/usr/bin/env python3
#
# Copyright 2026 Ettus Research, a National Instruments Brand
#
# SPDX-License-Identifier: GPL-3.0-or-later
#
"""End-to-end TX->RF->RX test for the combined txrx_a0 image (4096-point cores).

No golden waveform file is involved: the FPGA's own ofdm_tx modulates the
golden payload, the waveform is RECORDED into DRAM by replay0, then PLAYED to
the radio at the full 491.52 MSps and received over the RF cable by ofdm_rx:

  Host dibits -> ofdm_tx (<=250 MSps) -> replay0 RECORD (DRAM)
  replay0 PLAY (491.52 MSps, continuous repeat) -> radio0 TX -> [RF A:0 cable]
      -> radio0 RX -> ofdm_rx -> host dibits  == the golden payload?

Both Replay TX and radio RX run continuously. The host only drains the much
lower-rate recovered-payload stream from ofdm_rx_sl and scores it; there are no
timed captures, gaps, re-arm pulses, or per-cycle host TX operations.

Usage:
    UHD_MODULE_PATH=<dir with only librfnoc-oot_tum.so> SHOW_PLOTS=0 \
        python3 txrx_replay_cycle.py [--bursts=N]
        [--frames=3] [--tx-ant=...] [--rx-ant=...]

Without --bursts (or with --bursts=0) streaming runs until Ctrl-C. For CLI
compatibility, --bursts now means the number of replay-buffer cycles to score;
--frames fixes the number of OFDM frames in one replay-buffer cycle.
"""

import atexit
import os
import queue
import sys
import threading
import time

import numpy as np

# UHD must see the OOT controller plugin before ``import uhd`` constructs its
# block factory. The in-tree build/lib directory also contains CMake files, so
# pointing UHD_MODULE_PATH at that directory makes UHD try to dlopen unrelated
# files. A direct path to the shared object is both supported and unambiguous.
_HERE = os.path.dirname(os.path.abspath(__file__))
_LOCAL_UHD_PLUGIN = os.path.join(_HERE, "build", "lib", "librfnoc-oot_tum.so")
_LOCAL_PYTHON = os.path.join(_HERE, "build", "python")
if os.path.isdir(_LOCAL_PYTHON) and _LOCAL_PYTHON not in sys.path:
    sys.path.insert(0, _LOCAL_PYTHON)
if os.path.isfile(_LOCAL_UHD_PLUGIN):
    configured = os.environ.get("UHD_MODULE_PATH", "")
    local_lib_dir = os.path.dirname(_LOCAL_UHD_PLUGIN)
    entries = [p for p in configured.split(os.pathsep) if p]
    entries = [p for p in entries if os.path.abspath(p) != local_lib_dir]
    if _LOCAL_UHD_PLUGIN not in entries:
        entries.insert(0, _LOCAL_UHD_PLUGIN)
    os.environ["UHD_MODULE_PATH"] = os.pathsep.join(entries)

import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl, OfdmRxSlBlockControl

import ofdm_stream_utils as base
import mmwave_control

# RF constants come from ofdm_config.yaml; aliased here because
# diag_replay_continuous.py imports them as tr.FREQ etc.
FREQ = base.FREQ
TX_GAIN = base.TX_GAIN
RX_GAIN = base.RX_GAIN

def arg(name, default=None, cast=str):
    for a in sys.argv:
        if a.startswith(f"--{name}="):
            return cast(a.split("=", 1)[1])
    return default


def pack_frame_words(dibits):
    """Pack one frame of dibits into 32-bit words, LSB-first (dibit p at
    bits [2p +: 2]), padded to a whole word -- the FPGA unpacker drains the
    per-frame pad. Returns sc16-CPU-layout words ready for tx_streamer.send."""
    n_words = -(-len(dibits) // 16)
    d = np.zeros(n_words * 16, dtype=np.uint32)
    d[:len(dibits)] = dibits
    w = np.zeros(n_words, dtype=np.uint32)
    for p in range(16):
        w |= d[p::16] << (2 * p)
    return base.half_swap(w)   # pre-swap so the wire carries the intended word


def score_burst(dib, off, gbits, n_rep):
    """Score one burst's dibits against the golden payload. Resolves the
    burst's QPSK phase ambiguity (xor/swap) on its first frame, then scores
    every frame. Returns (err_bits, cmp_bits, good_frames, bad) where bad is
    a list of (frame-in-burst, bit errors) with -1 = missing/truncated."""
    bxor, bswap, bfirst = 0, False, -1
    seg0 = dib[off:off + base.NUM_TX_SAMPS]
    n0 = len(seg0)   # may be a prefix: the packer keeps the last <16 dibits
    if n0 >= base.NUM_TX_SAMPS - 16:
        for xc in range(4):
            for sw in (False, True):
                e = int(np.count_nonzero(
                    base.dibits_to_bits(base.transform_dibits(seg0, xc, sw))
                    != gbits[:2 * n0]))
                if bfirst < 0 or e < bfirst:
                    bfirst, bxor, bswap = e, xc, sw
    err = bits = good = 0
    bad = []
    for f in range(n_rep):
        seg = dib[off + f * base.NUM_TX_SAMPS: off + (f + 1) * base.NUM_TX_SAMPS]
        n_cmp = len(seg)
        # The final <=12 dibits of the burst's last frame never leave the
        # core's 16-dibit packer, so that frame is compared on its prefix.
        if n_cmp < base.NUM_TX_SAMPS - 16:
            bad.append((f, -1))
            continue
        e = int(np.count_nonzero(
            base.dibits_to_bits(base.transform_dibits(seg, bxor, bswap))
            != gbits[:2 * n_cmp]))
        err += e
        bits += 2 * n_cmp
        if e == 0:
            good += 1
        else:
            bad.append((f, e))
    return err, bits, good, bad


def main():
    n_cycles = arg("bursts", 0, int)   # 0 = run until Ctrl-C
    n_rep = arg("frames", 1, int)
    tx_ant = arg("tx-ant")
    rx_ant = arg("rx-ant")
    if n_rep <= 0 or n_cycles < 0:
        print("FAIL: --frames must be positive and --bursts non-negative")
        sys.exit(2)

    golden = base.load_dibits(base.PAYLOAD_HEX)[:base.NUM_TX_SAMPS]
    frame_samps = base.NUM_RX_SAMPS
    wave_samps = n_rep * frame_samps
    wave_bytes = wave_samps * 4
    print(f"Replay cycle: {n_rep} frames = {wave_samps} samples "
          f"({wave_samps / base.RATE * 1e6:.1f} us); continuous TX and RX")
    if any(a.startswith("--period-us=") for a in sys.argv):
        print("NOTE: --period-us is ignored in continuous streaming mode")

    # Optional TMYTEK mmWave frontend (UDBox up/down converter + BBox
    # beamformer). Controlled by mmwave.enable in ofdm_config.yaml; every
    # module listed under mmwave.devices is activated before the RF chain
    # starts. Settings persist in the modules, so releasing them at exit is
    # enough -- no per-cycle interaction is needed.
    mmwave = mmwave_control.connect_mmwave_frontends(
        base.CONFIG.get("mmwave"), os.path.dirname(base.CONFIG_YAML), FREQ)
    if mmwave is not None:
        atexit.register(mmwave.shutdown)
        print(f"mmWave frontend active: {len(mmwave.active)} module(s) "
              f"configured (IF {FREQ/1e9:.3f} GHz)")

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
    # Register the FULL static paths in the software graph. Without this, UHD
    # neither forwards actions nor propagates properties across the static
    # hops:
    #  * radio -> ofdm_rx: RX stream commands could not reach the radio
    #    ("no neighbour found" -> radio never captures).
    #  * ofdm_tx -> replay -> radio: the TICK RATE never reached the replay
    #    block (get_tick_rate() == 0), so timed play() commands converted
    #    their time_spec with tick_rate 0 -> timestamps in the past -> the
    #    radio dropped every burst as LATE ('L' flags, 0 peaks).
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
    # DIGITAL loopback diagnostic: route the radio's TX sample stream straight
    # to its RX inside the FPGA (bypassing the DAC/RF/cable/antennas). Isolates
    # the replay->radio->ofdm_rx chain from the RF path.
    dig_lb = os.environ.get("DIGITAL_LOOPBACK", "0") != "0"
    radio.poke32(0x1000, 1 if dig_lb else 0)
    print(f"RF: {FREQ/1e9:.3f} GHz, TX {TX_GAIN} dB (ant "
          f"{radio.get_tx_antenna(0)}), RX {RX_GAIN} dB (ant "
          f"{radio.get_rx_antenna(0)}); "
          f"digital loopback {'ON' if dig_lb else 'OFF'}")

    # ---------------- Phase 1: modulate + record into DRAM ----------------
    replay.record(0, wave_bytes, 0)
    time.sleep(0.1)

    if hasattr(ofdm_tx, "set_enable"):
        ofdm_tx.set_enable(True)
    else:
        ofdm_tx.poke32(1 * 4, 1)   # REG_ENABLE

    words = np.concatenate([pack_frame_words(golden) for _ in range(n_rep)])
    md = uhd.types.TXMetadata()
    md.start_of_burst = True
    md.end_of_burst = True
    md.has_time_spec = False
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
        print("FAIL: the modulator did not fill the DRAM record buffer. "
              "Check ofdm_tx enable/payload path (REG_TX_PAYLOAD_READY).")
        sys.exit(1)

    # ---------------- Phase 2: continuous playback + continuous RX ----------------
    ofdm_rx.set_freq_correction_en(True)
    ofdm_rx.set_start(True)
    print(f"Running {n_cycles} replay cycles" if n_cycles > 0
          else "Running until Ctrl-C")
    gbits = base.dibits_to_bits(golden)
    raw_keep = []           # most recent receives, for the .npy dump
    raw_keep_words = 0
    got = 0
    peaks = 0
    off = None
    total_err = 0
    total_bits = 0
    last_cycle_err = 0
    good = 0
    n_bad = 0
    bad = []                # first 20 bad frames, for the report
    dibits_per_cycle = n_rep * base.NUM_TX_SAMPS
    pending = np.zeros(0, dtype=np.uint8)
    scored = 0
    phase_xor = None
    phase_swap = None
    t_status = time.monotonic()

    def score_pending():
        """Score all complete replay cycles currently in the RX stream."""
        nonlocal pending, off, phase_xor, phase_swap
        nonlocal total_err, total_bits, last_cycle_err, good, n_bad, scored
        if off is None:
            if len(pending) < 2 * base.NUM_TX_SAMPS:
                return
            bst = base.align_and_score(
                pending[:2 * base.NUM_TX_SAMPS], golden)
            if bst is None:
                return
            off, phase_xor, phase_swap = bst[:3]

        available = (len(pending) - off) // dibits_per_cycle
        if n_cycles > 0:
            available = min(available, n_cycles - scored)
        if available <= 0:
            return

        # The equalizer ambiguity is stable in a gap-free stream. Score every
        # currently available frame in one NumPy operation instead of pausing
        # recv() for thousands of small per-frame allocations.
        nframes = available * n_rep
        ndibits = available * dibits_per_cycle
        segment = pending[off:off + ndibits]
        transformed = base.transform_dibits(segment, phase_xor, phase_swap)
        bits = base.dibits_to_bits(transformed).reshape(nframes, -1)
        frame_errs = np.count_nonzero(bits != gbits, axis=1)
        cycle_errs = frame_errs.reshape(available, n_rep).sum(axis=1)
        total_err += int(frame_errs.sum())
        total_bits += int(bits.size)
        last_cycle_err = int(cycle_errs[-1])
        good += int(np.count_nonzero(frame_errs == 0))
        bad_idx = np.flatnonzero(frame_errs)
        n_bad += len(bad_idx)
        for f in bad_idx[:max(0, 20 - len(bad))]:
            bad.append((scored * n_rep + int(f), int(frame_errs[f])))
        scored += available
        pending = pending[off + ndibits:]
        off = 0

    # recv() must never wait for BER scoring. A dedicated drain worker owns the
    # streamer and hands large chunks to the scorer through an unbounded queue;
    # vectorized scoring is faster than the incoming recovered-payload rate, so
    # the queue remains short in steady state.
    rx_queue = queue.SimpleQueue()
    rx_stop = threading.Event()
    rx_stats = {"words": 0, "errors": 0, "exception": None}

    def drain_rx():
        worker_md = uhd.types.RXMetadata()
        worker_buf = np.zeros((1, 65536), dtype=np.uint32)
        while not rx_stop.is_set():
            try:
                n = rx_streamer.recv(worker_buf, worker_md, timeout=0.25)
            except Exception as ex:
                rx_stats["exception"] = ex
                break
            if "none" not in str(worker_md.error_code).lower():
                rx_stats["errors"] += 1
            if n > 0:
                rx_stats["words"] += n
                rx_queue.put(worker_buf[0, :n].copy())

    peak0 = ofdm_rx.get_peak_count()
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
    cmd.stream_now = True
    rx_streamer.issue_stream_cmd(cmd)
    replay.config_play(0, wave_bytes, 0)
    replay.play(0, wave_bytes, 0, uhd.types.TimeSpec(0.0), True)
    rx_thread = threading.Thread(target=drain_rx, daemon=True)
    rx_thread.start()
    print("Replay repeat and continuous RX started")
    try:
        while n_cycles <= 0 or scored < n_cycles:
            try:
                chunk = rx_queue.get(timeout=1.0)
            except queue.Empty:
                if rx_stats["exception"] is not None:
                    raise RuntimeError("continuous RX drain failed") from rx_stats["exception"]
                continue
            n = len(chunk)
            got += n
            raw_keep.append(chunk)
            raw_keep_words += n
            while raw_keep and raw_keep_words - len(raw_keep[0]) >= 1000000:
                raw_keep_words -= len(raw_keep.pop(0))
            pending = np.concatenate(
                [pending, base.unpack_words_to_dibits(chunk)])
            score_pending()
            if time.monotonic() - t_status >= 1.0:
                t_status = time.monotonic()
                print(f"\r{scored} cycles: {good}/{scored * n_rep} bit-exact "
                      f"frames, cycle {scored}: {last_cycle_err} bit errors, "
                      f"{got} payload words",
                      end="", flush=True)
    except KeyboardInterrupt:
        print("\nStopped by Ctrl-C")
    else:
        print()

    finally:
        rx_stop.set()
        stop = uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont)
        stop.stream_now = True
        rx_streamer.issue_stream_cmd(stop)
        rx_thread.join(timeout=2.0)
        replay.stop(0)

    peaks = ofdm_rx.get_peak_count() - peak0
    exp_frames = scored * n_rep
    print(f"Captured {got} payload words continuously; scored {scored} cycles; "
          f"drained {rx_stats['words']} words; metadata errors "
          f"{rx_stats['errors']}; sync peaks {peaks}; "
          f"PL_OVERFLOW={ofdm_rx.peek32(0x1C)}"
          if got else "Captured nothing")
    np.save(os.path.join(_HERE, "txrx_replay_raw.npy"),
            np.concatenate(raw_keep) if raw_keep
            else np.zeros(0, dtype=np.uint32))

    if off is None:
        print(f"FAIL: could not align the continuous stream to the golden payload "
              f"(sync peaks {peaks}; 0 peaks => nothing reached ofdm_rx)")
        sys.exit(1)

    if bad:
        print(f"Bad frames ({n_bad} total; frame#: bit errors): " +
              " ".join(f"{f}:{e}" for f, e in bad) +
              (" ..." if n_bad > len(bad) else ""))
    ber = total_err / max(1, total_bits)
    ok = exp_frames > 0 and (good + n_bad >= exp_frames - 1) and (ber < 1e-4)
    print(f"Scored (off={off}, continuous stream): "
          f"{good}/{exp_frames} bit-exact frames, BER {ber:.2e}")
    print(("PASS" if ok else "FAIL") +
          ": gap-free device-side TX via replay, continuous RX")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()