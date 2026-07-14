#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Continuous Replay TX with repeated RF-cable raw RX waveform checks.

This script is for the X4_400 TX Replay image:

    host payload -> ofdm_tx_sl -> Replay#0 -> Radio#0 TX -> RF cable -> Radio#1 RX -> host

The image used here does not contain ofdm_rx_sl, so the RX-side check is raw
waveform correlation against ofdm_tx_expected.hex. Recovered payload-bit BER
requires a bitfile that routes Radio#1 RX through ofdm_rx_sl.
"""

import os
import sys
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl
from tx_verify_replay import (
    BYTES_PER_SAMP,
    DEV,
    DIBITS,
    NSAMP,
    REPLAY_BYTES,
    REPLAY_FRAMES,
    capture_radio_loopback,
    download_replay_buffer,
    feed_until_loop_captured,
    load_hex,
    pack_payload,
    score_against_golden,
    wait_replay_full,
)


RATE = float(os.environ.get("RATE", os.environ.get("MCR", "400e6")))
FREQ = float(os.environ.get("FREQ", "1.5e9"))
TX_GAIN = float(os.environ.get("TX_GAIN", "10"))
RX_GAIN = float(os.environ.get("RX_GAIN", "10"))
BURST_FRAMES = int(os.environ.get("BURST_FRAMES", "4"))
DURATION = float(os.environ.get("DURATION", "-1"))
SLEEP_SEC = float(os.environ.get("SLEEP_SEC", "0.2"))
LOCK_SCORE = float(os.environ.get("LOCK_SCORE", "0.70"))
PAYLOAD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ofdm_tx_input.hex")


def recv_burst(rx_streamer, num_samps):
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = num_samps
    cmd.stream_now = True
    rx_streamer.issue_stream_cmd(cmd)

    md = uhd.types.RXMetadata()
    out = np.zeros((1, num_samps), np.uint32)
    got = 0
    while got < num_samps:
        n = rx_streamer.recv(out[:, got:], md, timeout=2.0)
        if md.error_code != uhd.types.RXMetadataErrorCode.none:
            print(f"RF RX metadata error after {got} samples: {md.strerror()}")
            break
        if n <= 0:
            break
        got += n
    return out[0, :got]


def main():
    graph = uhd.rfnoc.RfnocGraph(DEV)
    stream_args = uhd.usrp.StreamArgs("sc16", "sc16")
    stream_args.args = "spp=1024"

    tx_streamer = graph.create_tx_streamer(1, stream_args)
    replay_download_streamer = graph.create_rx_streamer(1, stream_args)
    rf_rx_streamer = graph.create_rx_streamer(1, stream_args)

    ofdm_tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    replay = uhd.rfnoc.ReplayBlockControl(graph.get_block("0/Replay#0"))
    radio_tx = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))
    radio_rx = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#1"))

    graph.connect(tx_streamer, 0, ofdm_tx.get_unique_id(), 0)
    graph.connect(replay.get_unique_id(), 1, replay_download_streamer, 0)
    graph.connect(radio_rx.get_unique_id(), 0, rf_rx_streamer, 0)
    graph.commit()

    radio_tx.set_rate(RATE)
    radio_rx.set_rate(RATE)
    radio_tx.set_tx_frequency(FREQ, 0)
    radio_rx.set_rx_frequency(FREQ, 0)
    radio_tx.set_tx_gain(TX_GAIN, 0)
    radio_rx.set_rx_gain(RX_GAIN, 0)
    print(
        f"TX Radio#0 -> RF cable -> RX Radio#1 @ {RATE/1e6:.1f} MSps, "
        f"freq={FREQ/1e9:.3f} GHz, tx_gain={TX_GAIN:g} dB, rx_gain={RX_GAIN:g} dB"
    )

    replay.set_record_type("sc16", 0)
    replay.set_play_type("sc16", 0)
    replay.set_play_type("sc16", 1)
    replay.set_max_items_per_packet(1024, 0)
    replay.set_max_items_per_packet(1024, 1)

    payload_words = pack_payload(load_hex(PAYLOAD, np.uint8)[:DIBITS])
    if not feed_until_loop_captured(tx_streamer, ofdm_tx, payload_words):
        print("FAIL: ofdm_tx payload loop did not capture one payload frame")
        return 2

    print(f"Recording {REPLAY_FRAMES} OFDM frames ({REPLAY_BYTES} bytes) into Replay")
    replay.record(0, REPLAY_BYTES, 0)
    ofdm_tx.set_enable(True)
    if not wait_replay_full(replay, REPLAY_BYTES, timeout=3.0):
        ofdm_tx.set_enable(False)
        return 2
    ofdm_tx.set_enable(False)

    print("Checking Replay contents before RF transmit")
    replay_capture = download_replay_buffer(replay, replay_download_streamer, REPLAY_FRAMES * NSAMP)
    replay_score = score_against_golden(replay_capture, "replay download")
    if replay_score < LOCK_SCORE:
        print("FAIL: Replay buffer does not contain the expected OFDM waveform")
        return 1

    print("Starting indefinite Replay playback into Radio#0 TX")
    replay.play(0, REPLAY_BYTES, 0, uhd.types.TimeSpec(0.0), True)
    start = time.monotonic()
    burst_samps = BURST_FRAMES * NSAMP
    n_bursts = 0
    n_locked = 0
    try:
        while DURATION < 0 or time.monotonic() - start < DURATION:
            cap = recv_burst(rf_rx_streamer, burst_samps)
            n_bursts += 1
            if len(cap) >= 2 * NSAMP:
                score = score_against_golden(cap, f"rf burst {n_bursts}")
                locked = score >= LOCK_SCORE
                n_locked += int(locked)
                print(
                    f"RF burst {n_bursts}: {'LOCK' if locked else 'NOLOCK'} "
                    f"score={score:.3f} locked={n_locked}/{n_bursts}"
                )
            else:
                print(f"RF burst {n_bursts}: too few samples ({len(cap)}/{burst_samps})")
            time.sleep(SLEEP_SEC)
    except KeyboardInterrupt:
        pass
    finally:
        print("Stopping Replay playback")
        replay.stop(0)
        ofdm_tx.set_loop_enable(False)

    if n_bursts == 0:
        return 2
    return 0 if n_locked else 1


if __name__ == "__main__":
    sys.exit(main())
