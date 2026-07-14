#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify the X4_400 OFDM TX -> Replay -> Radio path.

This is the TX-only test for the X4_400 replay image:

    host payload -> ofdm_tx_sl -> Replay#0 record -> Replay#0 play -> Radio#0

The replay block must be controlled by the host. A static NoC connection through
Replay is not enough by itself; we explicitly record a few OFDM frames into DRAM
and then play that buffer continuously into the radio so the radio is decoupled
from Python/host scheduling.
"""

import os
import sys
import threading
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl


MCR = float(os.environ.get("MCR", "400e6"))
RATE = float(os.environ.get("RATE", str(MCR)))
DEV = (
    f"addr=10.157.161.243, master_clock_rate={MCR}, "
    "num_recv_frames=4096, recv_frame_size=1472, recv_buff_size=50000000, "
    "num_send_frames=4096, send_frame_size=8000, send_buff_size=50000000"
)

HERE = os.path.dirname(os.path.abspath(__file__))
PAYLOAD = os.path.join(HERE, "ofdm_tx_input.hex")
GOLDEN_WF = os.path.join(HERE, "ofdm_tx_expected.hex")

NSAMP = 8960
DIBITS = 4560
DPW = 16
BYTES_PER_SAMP = 4
REPLAY_FRAMES = int(os.environ.get("REPLAY_FRAMES", "16"))
REPLAY_BYTES = REPLAY_FRAMES * NSAMP * BYTES_PER_SAMP
HOLD_SEC = float(os.environ.get("HOLD_SEC", "0"))


def load_hex(path, dtype=np.uint32):
    return np.loadtxt(path, dtype=dtype, converters={0: lambda s: int(s, 16)}).reshape(-1)


def half_swap(words):
    w = np.asarray(words, dtype=np.uint32)
    return (((w & 0xFFFF) << 16) | ((w >> 16) & 0xFFFF)).astype(np.uint32)


def pack_payload(payload):
    d = (np.asarray(payload).reshape(-1) & 3).astype(np.uint32)
    d = d[:DIBITS]
    pad = (-len(d)) % DPW
    if pad:
        d = np.concatenate([d, np.zeros(pad, dtype=np.uint32)])
    cols = d.reshape(-1, DPW)
    words = np.zeros(cols.shape[0], dtype=np.uint32)
    for pos in range(DPW):
        words |= (cols[:, pos] & 3) << (2 * pos)
    return half_swap(words)


def complex_sc16(words, swap_halves=True):
    w = half_swap(words) if swap_halves else np.asarray(words, dtype=np.uint32)
    i = ((w >> 16) & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
    q = (w & 0xFFFF).astype(np.uint16).view(np.int16).astype(np.float64)
    return i + 1j * q


def wait_replay_full(replay, num_bytes, timeout):
    deadline = time.monotonic() + timeout
    last = -1
    while time.monotonic() < deadline:
        full = replay.get_record_fullness(0)
        if full != last:
            print(f"Replay fullness: {full}/{num_bytes} bytes")
            last = full
        if full >= num_bytes:
            return True
        time.sleep(0.05)
    print(f"Replay did not fill: {replay.get_record_fullness(0)}/{num_bytes} bytes")
    return False


def feed_until_loop_captured(txs, tx, words):
    data = np.tile(words, 32).reshape(1, -1)
    stop = threading.Event()

    def feed():
        md = uhd.types.TXMetadata()
        first = True
        while not stop.is_set():
            md.start_of_burst = first
            md.end_of_burst = False
            txs.send(data, md, timeout=1.0)
            first = False
        md.start_of_burst = False
        md.end_of_burst = True
        try:
            txs.send(data[:, :0], md, timeout=1.0)
        except RuntimeError:
            pass

    tx.set_enable(False)
    tx.set_loop_enable(True)
    worker = threading.Thread(target=feed, daemon=True)
    worker.start()

    deadline = time.monotonic() + 3.0
    captured = False
    while time.monotonic() < deadline:
        try:
            captured = bool(tx.get_loop_captured())
        except AttributeError:
            captured = not bool(tx.get_tx_payload_ready())
        if captured:
            break
        time.sleep(0.001)
    stop.set()
    worker.join(timeout=2.0)
    return captured


def capture_radio_loopback(rxs, num_samps):
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = num_samps
    cmd.stream_now = True
    rxs.issue_stream_cmd(cmd)

    md = uhd.types.RXMetadata()
    out = np.zeros((1, num_samps), np.uint32)
    got = 0
    while got < num_samps:
        n = rxs.recv(out[:, got:], md, timeout=2.0)
        if md.error_code != uhd.types.RXMetadataErrorCode.none:
            print(f"RX metadata error: {md.strerror()}")
            break
        if n <= 0:
            break
        got += n

    return out[0, :got]


def download_replay_buffer(replay, rxs, num_samps):
    replay.config_play(0, num_samps * BYTES_PER_SAMP, 1)
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = num_samps
    cmd.stream_now = False
    cmd.time_spec = uhd.types.TimeSpec(0.0)
    rxs.issue_stream_cmd(cmd)

    md = uhd.types.RXMetadata()
    out = np.zeros((1, num_samps), np.uint32)
    got = 0
    while got < num_samps:
        n = rxs.recv(out[:, got:], md, timeout=2.0)
        if md.error_code != uhd.types.RXMetadataErrorCode.none:
            print(f"Replay download metadata error: {md.strerror()}")
            break
        if n <= 0:
            break
        got += n
    return out[0, :got]


def best_corr(cap, golden):
    best_off, best_score = -1, 0.0
    for off in range(0, len(cap) - NSAMP, 4):
        seg = cap[off : off + NSAMP]
        denom = np.linalg.norm(golden) * np.linalg.norm(seg) + 1e-9
        score = abs(np.vdot(golden, seg)) / denom
        if score > best_score:
            best_off, best_score = off, score
    return best_off, best_score


def lane_permute(words, perm):
    w = np.asarray(words, dtype=np.uint32)
    trim = len(w) - (len(w) % 4)
    if trim == 0:
        return w
    out = w.copy()
    out[:trim] = w[:trim].reshape(-1, 4)[:, perm].reshape(-1)
    return out


def score_against_golden(capture, label="capture"):
    golden_words = load_hex(GOLDEN_WF, np.uint32)[:NSAMP]
    golden = complex_sc16(golden_words, swap_halves=True)
    cap = complex_sc16(capture, swap_halves=True)

    mag = np.abs(cap)
    print(
        f"{label} stats: rms={np.sqrt((mag**2).mean()):.0f} "
        f"max={mag.max():.0f} nonzero={np.count_nonzero(mag)}/{len(mag)}"
    )

    permutations = [
        ("0123", (0, 1, 2, 3)),
        ("3210", (3, 2, 1, 0)),
        ("1032", (1, 0, 3, 2)),
        ("2301", (2, 3, 0, 1)),
        ("0321", (0, 3, 2, 1)),
        ("2103", (2, 1, 0, 3)),
    ]
    best = ("", "", "", -1, 0.0)
    for swap_halves in (True, False):
        for pname, perm in permutations:
            trial = complex_sc16(lane_permute(capture, perm), swap_halves=swap_halves)
            variants = [
                ("normal", trial),
                ("conj", np.conjugate(trial)),
                ("iqswap", trial.imag + 1j * trial.real),
                ("iqswap_conj", np.conjugate(trial.imag + 1j * trial.real)),
            ]
            for vname, vec in variants:
                off, score = best_corr(vec, golden)
                if score > best[4]:
                    best = ("halfswap" if swap_halves else "raw32", pname, vname, off, score)
    print(
        "best frame correlation with golden waveform: "
        f"{best[4]:.3f} at offset {best[3]} ({best[0]}, lanes {best[1]}, {best[2]})"
    )
    return best[4]


def main():
    graph = uhd.rfnoc.RfnocGraph(DEV)
    stream_args = uhd.usrp.StreamArgs("sc16", "sc16")
    stream_args.args = "spp=1024"
    txs = graph.create_tx_streamer(1, stream_args)
    rxs_radio = graph.create_rx_streamer(1, stream_args)
    rxs_replay = graph.create_rx_streamer(1, stream_args)

    tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    replay = uhd.rfnoc.ReplayBlockControl(graph.get_block("0/Replay#0"))
    radio = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))

    graph.connect(txs, 0, tx.get_unique_id(), 0)
    graph.connect(radio.get_unique_id(), 0, rxs_radio, 0)
    graph.connect(replay.get_unique_id(), 1, rxs_replay, 0)
    graph.commit()

    radio.set_rate(RATE)
    radio.poke32(0x1000, 1)
    print(f"Radio0 digital loopback ON, rate={radio.get_rate()/1e6:.1f} MSps")

    replay.set_record_type("sc16", 0)
    replay.set_play_type("sc16", 0)
    replay.set_play_type("sc16", 1)
    replay.set_max_items_per_packet(1024, 0)
    replay.set_max_items_per_packet(1024, 1)
    print(f"Replay memory: {replay.get_mem_size() // (1024 * 1024)} MiB")
    print(f"Recording {REPLAY_FRAMES} OFDM frames ({REPLAY_BYTES} bytes) into Replay#0 port 0")

    payload_words = pack_payload(load_hex(PAYLOAD, np.uint8))
    if not feed_until_loop_captured(txs, tx, payload_words):
        print("FAIL: ofdm_tx payload loop did not capture one payload frame")
        return 2

    replay.record(0, REPLAY_BYTES, 0)
    tx.set_enable(True)
    if not wait_replay_full(replay, REPLAY_BYTES, timeout=3.0):
        tx.set_enable(False)
        return 2
    tx.set_enable(False)

    print("Downloading recorded Replay buffer directly from Replay#0 port 1")
    replay_capture = download_replay_buffer(replay, rxs_replay, REPLAY_FRAMES * NSAMP)
    print(f"downloaded {len(replay_capture)} replay samples")
    replay_score = (
        score_against_golden(replay_capture, "replay download")
        if len(replay_capture) >= 2 * NSAMP
        else 0.0
    )

    print("Starting continuous Replay playback into Radio#0")
    replay.play(0, REPLAY_BYTES, 0, uhd.types.TimeSpec(0.0), True)
    time.sleep(0.1)

    capture = capture_radio_loopback(rxs_radio, 12 * NSAMP)
    print(f"captured {len(capture)} samples")

    if len(capture) < 2 * NSAMP:
        replay.stop(0)
        tx.set_loop_enable(False)
        radio.poke32(0x1000, 0)
        print("FAIL: too few samples captured")
        return 2
    radio_score = score_against_golden(capture, "radio loopback")
    if HOLD_SEC:
        if HOLD_SEC < 0:
            print("Replay is transmitting continuously. Press Ctrl-C to stop.")
            try:
                while True:
                    time.sleep(1.0)
            except KeyboardInterrupt:
                pass
        else:
            print(f"Keeping Replay playback running for {HOLD_SEC:.1f} s")
            time.sleep(HOLD_SEC)
    replay.stop(0)
    tx.set_loop_enable(False)
    radio.poke32(0x1000, 0)
    if replay_score > 0.7 and radio_score > 0.7:
        print("VERDICT: TX -> Replay -> Radio path valid")
        return 0
    if replay_score > 0.7:
        print("VERDICT: Replay recorded valid OFDM; radio/digital-loopback capture did not match")
        return 1
    print("VERDICT: Replay did not record a golden-matching OFDM frame")
    return 1


if __name__ == "__main__":
    sys.exit(main())
