#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Check continuous Replay -> Radio0 waveform quality via Radio0 digital loopback."""

import os
import sys
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl
from replay_rf_bits_live import (
    BYTES_PER_SAMP,
    DEV,
    RATE,
    REPLAY_FRAMES,
    feed_until_loop_captured,
    wait_replay_full,
)
from transceiver_rf_live import NUM_RX_SAMPS, PAYLOAD_HEX, load_dibits, pack_dibits_to_words
from tx_verify_replay import complex_sc16, lane_permute, load_hex, score_against_golden


HERE = os.path.dirname(os.path.abspath(__file__))
GOLDEN_WF = os.path.join(HERE, "ofdm_tx_expected.hex")


def frame_corr(words, golden, swap_halves=True, perm=(0, 1, 2, 3), variant="normal"):
    cap = complex_sc16(lane_permute(words, perm), swap_halves=swap_halves)
    if variant == "conj":
        cap = np.conjugate(cap)
    elif variant == "iqswap":
        cap = cap.imag + 1j * cap.real
    elif variant == "iqswap_conj":
        cap = np.conjugate(cap.imag + 1j * cap.real)
    denom = np.linalg.norm(golden) * np.linalg.norm(cap) + 1e-9
    return float(abs(np.vdot(golden, cap)) / denom)


def find_alignment(cap, golden):
    permutations = [
        ("0123", (0, 1, 2, 3)),
        ("3210", (3, 2, 1, 0)),
        ("1032", (1, 0, 3, 2)),
        ("2301", (2, 3, 0, 1)),
        ("0321", (0, 3, 2, 1)),
        ("2103", (2, 1, 0, 3)),
    ]
    variants = ("normal", "conj", "iqswap", "iqswap_conj")
    best = None
    for swap_halves in (True, False):
        for pname, perm in permutations:
            for variant in variants:
                for off in range(0, max(0, len(cap) - NUM_RX_SAMPS), 4):
                    seg = cap[off : off + NUM_RX_SAMPS]
                    score = frame_corr(seg, golden, swap_halves, perm, variant)
                    if best is None or score > best["score"]:
                        best = {
                            "score": score,
                            "off": off,
                            "swap_halves": swap_halves,
                            "perm_name": pname,
                            "perm": perm,
                            "variant": variant,
                        }
    return best


def capture(rxs, nsamps):
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = nsamps
    cmd.stream_now = True
    rxs.issue_stream_cmd(cmd)
    md = uhd.types.RXMetadata()
    out = np.zeros((1, nsamps), dtype=np.uint32)
    got = 0
    overflows = 0
    while got < nsamps:
        n = rxs.recv(out[:, got:], md, timeout=2.0)
        if md.error_code == uhd.types.RXMetadataErrorCode.overflow:
            overflows += 1
            continue
        if md.error_code != uhd.types.RXMetadataErrorCode.none:
            print(f"RX metadata error: {md.strerror()}")
            break
        if n <= 0:
            break
        got += n
    return out[0, :got], overflows


def main():
    graph = uhd.rfnoc.RfnocGraph(DEV)
    sa = uhd.usrp.StreamArgs("sc16", "sc16")
    sa.args = "spp=1024"
    txs = graph.create_tx_streamer(1, sa)
    rxs = graph.create_rx_streamer(1, sa)

    tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    replay = uhd.rfnoc.ReplayBlockControl(graph.get_block("0/Replay#0"))
    radio = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))

    graph.connect(txs, 0, tx.get_unique_id(), 0)
    graph.connect(radio.get_unique_id(), 0, rxs, 0)
    graph.commit()

    radio.set_rate(RATE)
    radio.poke32(0x1000, 1)
    replay.set_record_type("sc16", 0)
    replay.set_play_type("sc16", 0)
    replay.set_max_items_per_packet(1024, 0)

    golden_dibits = load_dibits(PAYLOAD_HEX)[:4560]
    payload_words = pack_dibits_to_words(golden_dibits).astype(np.uint32)
    replay_bytes = REPLAY_FRAMES * NUM_RX_SAMPS * BYTES_PER_SAMP

    if not feed_until_loop_captured(txs, tx, payload_words):
        print("FAIL: ofdm_tx payload loop did not capture")
        return 2
    replay.record(0, replay_bytes, 0)
    tx.set_enable(True)
    if not wait_replay_full(replay, replay_bytes, 3.0):
        return 2
    tx.set_enable(False)
    tx.set_loop_enable(False)

    print("Starting Replay playback into Radio0 digital loopback")
    replay.play(0, replay_bytes, 0, uhd.types.TimeSpec(0.0), True)
    time.sleep(0.1)
    cap, overflows = capture(rxs, REPLAY_FRAMES * NUM_RX_SAMPS)
    replay.stop(0)
    radio.poke32(0x1000, 0)

    golden_words = load_hex(GOLDEN_WF, np.uint32)[:NUM_RX_SAMPS]
    golden = complex_sc16(golden_words, swap_halves=True)
    score_against_golden(cap, "radio digital loopback")
    align = find_alignment(cap, golden)
    if align is None:
        print("FAIL: no full frame captured")
        return 1
    print(
        "alignment: "
        f"score={align['score']:.6f} off={align['off']} "
        f"swap={align['swap_halves']} lanes={align['perm_name']} variant={align['variant']}"
    )
    aligned = cap[align["off"] :]
    nframes = len(aligned) // NUM_RX_SAMPS
    print(f"captured {len(cap)} samples, frames={nframes}, overflows={overflows}")
    ok = 0
    for idx in range(nframes):
        seg = aligned[idx * NUM_RX_SAMPS : (idx + 1) * NUM_RX_SAMPS]
        score = frame_corr(
            seg,
            golden,
            align["swap_halves"],
            align["perm"],
            align["variant"],
        )
        if score > 0.99:
            ok += 1
        print(f"frame {idx:02d}: corr={score:.6f}")
    print(f"SUMMARY: {ok}/{nframes} frames corr>0.99")
    return 0 if ok == nframes and nframes > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
