#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify ofdm_tx + replay playback on the tx_replay_path DEBUG image.

Image topology (x440_X4_400_rfnoc_image_core_custom_ofdm_tx_replay_path):
    ep0  -> ofdm_tx -> replay0 port0 -> radio0 ch0 TX
    radio0 ch0 RX -> ep0 (raw sc16 to HOST)
    replay0 ports 1..3 <-> ep9..11 (HOST can read/write DRAM directly)

Phase A ("is ofdm_tx wrong?"): feed the golden payload into ofdm_tx, record
    its output into DRAM via replay port 0, then stream the SAME DRAM bytes
    back to the host via replay port 1 and compare word-for-word against the
    golden waveform (ofdm_tx_expected.hex). No radio involved.

Phase B (replay->radio integrity): turn on the radio digital loopback, play
    the DRAM buffer into radio ch0 TX (untimed), capture raw sc16 from radio
    ch0 RX at 491.52 MSps, and locate/compare the waveform against golden.
    Detects torn/late/underflowed playback that Phase A cannot see.

Usage:
    UHD_MODULE_PATH=<dir with only librfnoc-oot_tum.so> \
        python3 tx_replay_path_verify.py [--frames=3] [--skip-b]
"""

import os
import sys
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl

import transceiver_rx as base
import txrx_replay_cycle as tr

_HERE = os.path.dirname(os.path.abspath(__file__))


def arg(name, default=None, cast=str):
    for a in sys.argv:
        if a.startswith(f"--{name}="):
            return cast(a.split("=", 1)[1])
    return default


def best_shift_match(cap, ref):
    """Find the offset of ref inside cap via FFT cross-correlation of I.

    Returns (offset, matched_fraction, n_exact) for the best alignment,
    trying both half-swap interpretations of the captured words.
    """
    ref_i = ((ref >> 16) & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
    best = None
    for swap in (False, True):
        c = base.half_swap(cap) if swap else cap
        cap_i = ((c >> 16) & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
        n = len(cap_i)
        if n < len(ref_i):
            continue
        # FFT cross-correlation (I channel is enough to locate the frame)
        L = 1 << int(np.ceil(np.log2(n + len(ref_i))))
        X = np.fft.rfft(cap_i, L)
        Y = np.fft.rfft(ref_i[::-1], L)
        xc = np.fft.irfft(X * Y, L)
        off = int(np.argmax(xc[len(ref_i) - 1:n])) if n > len(ref_i) else 0
        seg = c[off:off + len(ref)]
        if len(seg) < len(ref):
            continue
        n_exact = int(np.count_nonzero(seg == ref))
        frac = n_exact / len(ref)
        if best is None or frac > best[1]:
            best = (off, frac, n_exact, swap)
    return best


def main():
    n_rep = arg("frames", 3, int)
    golden_payload = base.load_dibits(base.PAYLOAD_HEX)[:base.NUM_TX_SAMPS]
    golden_wave = base.load_words(base.WAVEFORM_HEX)      # item32 {I,Q}, 1 frame
    wave_samps = n_rep * base.NUM_RX_SAMPS
    wave_bytes = wave_samps * 4
    print(f"Golden: {len(golden_wave)} waveform words/frame, "
          f"{len(golden_payload)} payload dibits/frame; recording {n_rep} frames "
          f"({wave_bytes} bytes)")

    graph = uhd.rfnoc.RfnocGraph(base.DEVICE_ARGS)

    sa_tx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_tx.args = f"spp={base.SPP_TX}"
    tx_streamer = graph.create_tx_streamer(1, sa_tx)

    sa_rb = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_rb.args = "spp=1996"
    rb_streamer = graph.create_rx_streamer(1, sa_rb)   # replay port1 readback

    sa_rx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_rx.args = "spp=1996"
    rx_streamer = graph.create_rx_streamer(1, sa_rx)   # radio ch0 raw capture

    ofdm_tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    replay = uhd.rfnoc.ReplayBlockControl(graph.get_block("0/Replay#0"))
    radio = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))

    graph.connect(tx_streamer, 0, ofdm_tx.get_unique_id(), 0)
    graph.connect(replay.get_unique_id(), 1, rb_streamer, 0)
    graph.connect(radio.get_unique_id(), 0, rx_streamer, 0)
    graph.commit()

    radio.set_rate(base.RATE)
    radio.set_properties("spp=1996", 0)
    radio.poke32(0x1000, 0)

    # ---------------- Record: golden payload -> ofdm_tx -> DRAM ----------------
    replay.record(0, wave_bytes, 0)
    time.sleep(0.1)
    ofdm_tx.set_enable(True)
    print(f"ofdm_tx enable={ofdm_tx.get_enable()} "
          f"payload_ready={ofdm_tx.get_tx_payload_ready()}")

    words = np.concatenate([tr.pack_frame_words(golden_payload)
                            for _ in range(n_rep)])
    md = uhd.types.TXMetadata()
    md.start_of_burst = True
    md.end_of_burst = True
    md.has_time_spec = False
    n = tx_streamer.send(words.reshape(1, -1), md, timeout=10.0)
    t_end = time.monotonic() + 10.0
    full = 0
    while time.monotonic() < t_end:
        full = replay.get_record_fullness(0)
        if full >= wave_bytes:
            break
        time.sleep(0.05)
    print(f"Sent {n} payload words; record fullness {full}/{wave_bytes}")
    if full < wave_bytes:
        print("FAIL: record incomplete -- ofdm_tx did not emit a full waveform")
        sys.exit(1)

    # ---------------- Phase A: DRAM readback via replay port 1 ----------------
    print("\n=== Phase A: DRAM readback (no radio) ===")
    replay.config_play(0, wave_bytes, 1)
    cap = np.zeros((1, wave_samps), dtype=np.uint32)
    replay.play(0, wave_bytes, 1, uhd.types.TimeSpec(0.0), False)
    rx_md = uhd.types.RXMetadata()
    got = 0
    idle = 0
    while got < wave_samps and idle < 3:
        m = rb_streamer.recv(cap[:, got:], rx_md, timeout=2.0)
        if m == 0:
            idle += 1
            continue
        idle = 0
        got += m
    print(f"Readback: {got}/{wave_samps} words")
    rec = cap[0, :got]
    np.save(os.path.join(_HERE, "replay_dram_readback.npy"), rec)

    ok_a = False
    if got >= len(golden_wave):
        ref = np.tile(golden_wave, n_rep)[:got]
        for swap in (False, True):
            c = base.half_swap(rec) if swap else rec
            n_exact = int(np.count_nonzero(c[:len(ref)] == ref))
            frac = n_exact / len(ref)
            print(f"  swap={swap}: {n_exact}/{len(ref)} words bit-exact "
                  f"({100*frac:.2f}%)")
            if frac > 0.999:
                ok_a = True
        if not ok_a:
            b = best_shift_match(rec, golden_wave)
            if b:
                off, frac, n_exact, swap = b
                print(f"  best aligned match: offset={off} swap={swap} "
                      f"{n_exact}/{len(golden_wave)} exact ({100*frac:.2f}%)")
                ok_a = frac > 0.999
    print("Phase A:", "PASS -- ofdm_tx output in DRAM matches golden"
          if ok_a else "FAIL -- ofdm_tx output does NOT match golden "
          "(ofdm_tx or the record path is wrong)")

    if "--skip-b" in sys.argv:
        sys.exit(0 if ok_a else 1)

    # ---------------- Phase B: playback -> radio loopback -> host ----------------
    print("\n=== Phase B: replay -> radio ch0 TX -> digital loopback -> host ===")
    radio.poke32(0x1000, 1)
    cap_n = wave_samps + 65536
    capb = np.zeros((1, cap_n), dtype=np.uint32)

    t0 = radio.get_time_now() + uhd.types.TimeSpec(0.2)
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = cap_n
    cmd.stream_now = False
    cmd.time_spec = t0
    rx_streamer.issue_stream_cmd(cmd)

    replay.config_play(0, wave_bytes, 0)
    replay.play(0, wave_bytes, 0, t0 + uhd.types.TimeSpec(8192 / base.RATE), False)

    got = 0
    idle = 0
    while got < cap_n and idle < 4:
        m = rx_streamer.recv(capb[:, got:], rx_md, timeout=2.0)
        err = str(rx_md.error_code).lower()
        if m == 0:
            idle += 1
            continue
        idle = 0
        got += m
    radio.poke32(0x1000, 0)
    print(f"Captured {got}/{cap_n} raw radio samples")
    capb = capb[0, :got]
    np.save(os.path.join(_HERE, "replay_loopback_capture.npy"), capb)

    ok_b = False
    if got > len(golden_wave):
        b = best_shift_match(capb, golden_wave)
        if b:
            off, frac, n_exact, swap = b
            print(f"  frame 1 located at offset {off} (swap={swap}): "
                  f"{n_exact}/{len(golden_wave)} words bit-exact ({100*frac:.2f}%)")
            # check the remaining frames back-to-back from that offset
            for f in range(1, n_rep):
                s = off + f * len(golden_wave)
                seg = (base.half_swap(capb) if swap else capb)[s:s + len(golden_wave)]
                if len(seg) < len(golden_wave):
                    print(f"  frame {f+1}: capture too short")
                    break
                ne = int(np.count_nonzero(seg == golden_wave))
                print(f"  frame {f+1}: {ne}/{len(golden_wave)} bit-exact "
                      f"({100*ne/len(golden_wave):.2f}%)")
            ok_b = frac > 0.99
    print("Phase B:", "PASS -- radio loopback delivers the intact waveform"
          if ok_b else "FAIL -- playback through the radio is corrupt/torn "
          "(replay->radio rate or format problem)")

    sys.exit(0 if (ok_a and ok_b) else 1)


if __name__ == "__main__":
    main()
