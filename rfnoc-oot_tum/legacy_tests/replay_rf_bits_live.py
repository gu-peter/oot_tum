#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Replay-backed RF cable BER test for the combined X4_400 OFDM image.

Expected static FPGA route:

    host payload -> ofdm_tx_sl -> Replay#0 port 0 -> Radio#0 TX
    Radio#1 RX -> ofdm_rx_sl -> host

The script records valid OFDM samples into Replay once, starts infinite Replay
playback, then repeatedly captures bounded RX bursts and compares recovered dibits
against ofdm_tx_input.hex.
"""

import os
import sys
import threading
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmRxSlBlockControl, OfdmTxSlBlockControl
from transceiver_rf_live import (
    PAYLOAD_HEX,
    NUM_TX_SAMPS,
    NUM_RX_SAMPS,
    WORDS_PER_FRAME,
    SPP_RX,
    SPP_TX,
    align_fast,
    dibits_to_bits,
    load_dibits,
    pack_dibits_to_words,
    transform_dibits,
    unpack_words_to_dibits,
)


MCR = float(os.environ.get("MCR", "400e6"))
RATE = float(os.environ.get("RATE", str(MCR)))
FREQ = float(os.environ.get("FREQ", "1.0e9"))
TX_GAIN = float(os.environ.get("TX_GAIN", "15"))
RX_GAIN = float(os.environ.get("RX_GAIN", "25"))
REPLAY_FRAMES = int(os.environ.get("REPLAY_FRAMES", "16"))
BURST_FRAMES = int(os.environ.get("BURST_FRAMES", "2"))
BURST_IDLE_SEC = float(os.environ.get("BURST_IDLE_SEC", "0.20"))
DURATION = float(os.environ.get("DURATION", "30"))
ARM_SEC = float(os.environ.get("ARM_SEC", "0.03"))
RX_CMD_MODE = os.environ.get("RX_CMD_MODE", "cont")
RX_RESET_MODE = os.environ.get("RX_RESET_MODE", "start")
BYTES_PER_SAMP = 4

DEV = (
    f"addr=10.157.161.243, master_clock_rate={MCR}, "
    "num_recv_frames=4096, recv_frame_size=1472, recv_buff_size=50000000, "
    "num_send_frames=4096, send_frame_size=8000, send_buff_size=50000000"
)


def wait_replay_full(replay, num_bytes, timeout):
    deadline = time.monotonic() + timeout
    last = None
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


def feed_until_loop_captured(tx_streamer, ofdm_tx, payload_words):
    data = np.tile(payload_words, 32).reshape(1, -1).astype(np.uint32)
    stop = threading.Event()

    def feed():
        md = uhd.types.TXMetadata()
        first = True
        while not stop.is_set():
            md.start_of_burst = first
            md.end_of_burst = False
            tx_streamer.send(data, md, timeout=1.0)
            first = False
        md.start_of_burst = False
        md.end_of_burst = True
        try:
            tx_streamer.send(data[:, :0], md, timeout=1.0)
        except RuntimeError:
            pass

    ofdm_tx.set_enable(False)
    ofdm_tx.set_loop_enable(True)
    worker = threading.Thread(target=feed, daemon=True)
    worker.start()
    deadline = time.monotonic() + 5.0
    captured = False
    while time.monotonic() < deadline:
        try:
            captured = bool(ofdm_tx.get_loop_captured())
        except AttributeError:
            captured = not bool(ofdm_tx.get_tx_payload_ready())
        if captured:
            break
        time.sleep(0.001)
    stop.set()
    worker.join(timeout=2.0)
    return captured


def capture_burst(rx_streamer, ofdm_rx, nframes):
    if RX_RESET_MODE == "sync":
        try:
            ofdm_rx.sync_reset()
        except RuntimeError as exc:
            print(f"RX sync_reset exception: {exc}")
        time.sleep(0.01)
    else:
        ofdm_rx.set_start(False)
        time.sleep(0.002)
    ofdm_rx.set_freq_correction_en(True)
    ofdm_rx.set_start(True)
    time.sleep(ARM_SEC)

    num_words = nframes * WORDS_PER_FRAME
    out = np.zeros((1, num_words), dtype=np.uint32)

    if RX_CMD_MODE == "radio":
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
        cmd.num_samps = nframes * NUM_RX_SAMPS
        cmd.stream_now = True
        rx_streamer.issue_stream_cmd(cmd)
    elif RX_CMD_MODE == "words":
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
        cmd.num_samps = ((num_words + 7) // 8) * 8
        cmd.stream_now = True
        rx_streamer.issue_stream_cmd(cmd)
    else:
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
        cmd.stream_now = True
        rx_streamer.issue_stream_cmd(cmd)

    md = uhd.types.RXMetadata()
    got = 0
    overflows = 0
    deadline = time.monotonic() + 3.0
    while got < num_words and time.monotonic() < deadline:
        try:
            n = rx_streamer.recv(out[:, got:], md, timeout=0.5)
        except RuntimeError as exc:
            print(f"RX recv exception: {exc}")
            break
        if md.error_code == uhd.types.RXMetadataErrorCode.overflow:
            overflows += 1
            continue
        if md.error_code != uhd.types.RXMetadataErrorCode.none:
            if "timeout" in md.strerror().lower():
                continue
            print(f"RX metadata error: {md.strerror()}")
            break
        if n > 0:
            got += n
    if RX_CMD_MODE == "cont":
        stop_mode = getattr(
            uhd.types.StreamMode,
            "stop_cont",
            getattr(uhd.types.StreamMode, "stop_continuous", None),
        )
        try:
            rx_streamer.issue_stream_cmd(uhd.types.StreamCMD(stop_mode))
        except RuntimeError as exc:
            print(f"RX stop exception: {exc}")
    return out[0, :got], overflows


def peak_info(ofdm_rx):
    return (
        f"peakCount={ofdm_rx.get_peak_count()} "
        f"corr={ofdm_rx.get_peak_correlation()} "
        f"thr={ofdm_rx.get_peak_threshold()} "
        f"tOff={ofdm_rx.get_peak_toffset()} "
        f"fOff={ofdm_rx.get_peak_foffset()}"
    )


def score_bits(words, golden):
    recovered = unpack_words_to_dibits(words)
    best = align_fast(recovered, golden, fixed=None)
    if best is None:
        return None
    off, xor_c, swap, nerr, nbits = best
    seg = transform_dibits(recovered[off : off + len(golden)], xor_c, swap)
    return {
        "off": off,
        "xor": xor_c,
        "swap": swap,
        "nerr": nerr,
        "nbits": nbits,
        "ber": nerr / nbits,
        "bits": dibits_to_bits(seg),
    }


def run_stream_monitor(rx_streamer, ofdm_rx, golden, duration):
    ofdm_rx.set_start(False)
    time.sleep(0.01)
    ofdm_rx.set_freq_correction_en(True)
    ofdm_rx.set_start(True)
    time.sleep(ARM_SEC)

    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
    cmd.stream_now = True
    rx_streamer.issue_stream_cmd(cmd)

    buf_words = BURST_FRAMES * WORDS_PER_FRAME
    buf = np.zeros((1, buf_words), dtype=np.uint32)
    md = uhd.types.RXMetadata()
    start = time.monotonic()
    got_total = 0
    nwin = 0
    locked = 0
    overflows = 0
    print("Continuous RX stream monitor started")
    try:
        while duration < 0 or time.monotonic() - start < duration:
            got = 0
            deadline = time.monotonic() + 3.0
            while got < buf_words and time.monotonic() < deadline:
                try:
                    n = rx_streamer.recv(buf[:, got:], md, timeout=0.5)
                except RuntimeError as exc:
                    print(f"RX recv exception: {exc}")
                    return locked, nwin, overflows
                if md.error_code == uhd.types.RXMetadataErrorCode.overflow:
                    overflows += 1
                    continue
                if md.error_code != uhd.types.RXMetadataErrorCode.none:
                    if "timeout" in md.strerror().lower():
                        continue
                    print(f"RX metadata error: {md.strerror()}")
                    break
                if n > 0:
                    got += n
            got_total += got
            nwin += 1
            result = score_bits(buf[0, :got], golden) if got >= WORDS_PER_FRAME else None
            if result is None:
                print(
                    f"[{time.monotonic() - start:6.1f}s] NOLOCK "
                    f"words={got} total={got_total} overflows={overflows} {peak_info(ofdm_rx)}"
                )
            else:
                if result["ber"] == 0.0:
                    locked += 1
                state = "LOCK" if result["ber"] == 0.0 else "ERR"
                print(
                    f"[{time.monotonic() - start:6.1f}s] {state:4s} "
                    f"BER={result['ber']:.3e} ({result['nerr']}/{result['nbits']}) "
                    f"off={result['off']} xor={result['xor']} swap={result['swap']} "
                    f"words={got} total={got_total} ovf={overflows}"
                )
    finally:
        stop_mode = getattr(
            uhd.types.StreamMode,
            "stop_cont",
            getattr(uhd.types.StreamMode, "stop_continuous", None),
        )
        try:
            rx_streamer.issue_stream_cmd(uhd.types.StreamCMD(stop_mode))
        except RuntimeError as exc:
            print(f"RX stop exception: {exc}")
        ofdm_rx.set_start(False)
    return locked, nwin, overflows


def main():
    graph = uhd.rfnoc.RfnocGraph(DEV)
    sa_tx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_tx.args = f"spp={SPP_TX}"
    sa_rx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_rx.args = f"spp={SPP_RX}"
    tx_streamer = graph.create_tx_streamer(1, sa_tx)
    rx_streamer = graph.create_rx_streamer(1, sa_rx)

    ofdm_tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    ofdm_rx = OfdmRxSlBlockControl(graph.get_block("0/Ofdm_rx_sl#0"))
    replay = uhd.rfnoc.ReplayBlockControl(graph.get_block("0/Replay#0"))
    radio_tx = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))
    radio_rx = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#1"))

    graph.connect(tx_streamer, 0, ofdm_tx.get_unique_id(), 0)
    uhd.rfnoc.connect_through_blocks(
        graph, radio_rx.get_unique_id(), 0, ofdm_rx.get_unique_id(), 0)
    graph.connect(ofdm_rx.get_unique_id(), 0, rx_streamer, 0)
    graph.commit()

    radio_tx.set_rate(RATE)
    radio_rx.set_rate(RATE)
    radio_rx.set_properties(f"spp={SPP_RX}", 0)
    radio_tx.poke32(0x1000, 0)
    radio_rx.poke32(0x1000, 0)
    radio_tx.set_tx_frequency(FREQ, 0)
    radio_rx.set_rx_frequency(FREQ, 0)
    radio_tx.set_tx_gain(TX_GAIN, 0)
    radio_rx.set_rx_gain(RX_GAIN, 0)
    print(
        f"RF cable test: rate={RATE/1e6:.1f} MSps, "
        f"freq={FREQ/1e6:.3f} MHz, tx_gain={TX_GAIN:g}, rx_gain={RX_GAIN:g}, "
        f"rx_cmd_mode={RX_CMD_MODE}, rx_reset_mode={RX_RESET_MODE}"
    )

    replay.set_record_type("sc16", 0)
    replay.set_play_type("sc16", 0)
    replay.set_max_items_per_packet(1024, 0)
    replay_bytes = REPLAY_FRAMES * NUM_RX_SAMPS * BYTES_PER_SAMP
    print(f"Replay memory: {replay.get_mem_size() // (1024 * 1024)} MiB")
    print(f"Recording {REPLAY_FRAMES} OFDM frames ({replay_bytes} bytes)")

    golden = load_dibits(PAYLOAD_HEX)[:NUM_TX_SAMPS]
    payload_words = pack_dibits_to_words(golden).astype(np.uint32)
    if not feed_until_loop_captured(tx_streamer, ofdm_tx, payload_words):
        print("FAIL: ofdm_tx payload loop did not capture one payload frame")
        return 2

    replay.record(0, replay_bytes, 0)
    ofdm_tx.set_enable(True)
    if not wait_replay_full(replay, replay_bytes, timeout=3.0):
        ofdm_tx.set_enable(False)
        return 2
    ofdm_tx.set_enable(False)
    ofdm_tx.set_loop_enable(False)

    print("Starting infinite Replay playback into Radio#0")
    replay.play(0, replay_bytes, 0, uhd.types.TimeSpec(0.0), True)
    time.sleep(0.2)

    if RX_CMD_MODE == "stream":
        try:
            locked, nburst, total_overflows = run_stream_monitor(rx_streamer, ofdm_rx, golden, DURATION)
        finally:
            replay.stop(0)
        print(
            f"SUMMARY: {locked}/{nburst} windows BER 0, "
            f"total RX overflows={total_overflows}"
        )
        return 0 if nburst and locked == nburst and total_overflows == 0 else 1

    start = time.monotonic()
    nburst = 0
    locked = 0
    total_overflows = 0
    try:
        while DURATION < 0 or time.monotonic() - start < DURATION:
            words, overflows = capture_burst(rx_streamer, ofdm_rx, BURST_FRAMES)
            total_overflows += overflows
            nburst += 1
            result = score_bits(words, golden) if len(words) >= WORDS_PER_FRAME else None
            if result is None:
                print(
                    f"[{time.monotonic() - start:6.1f}s] NOLOCK "
                    f"words={len(words)} overflows={overflows} {peak_info(ofdm_rx)}"
                )
            else:
                if result["ber"] == 0.0:
                    locked += 1
                state = "LOCK" if result["ber"] == 0.0 else "ERR"
                print(
                    f"[{time.monotonic() - start:6.1f}s] {state:4s} "
                    f"BER={result['ber']:.3e} ({result['nerr']}/{result['nbits']}) "
                    f"off={result['off']} xor={result['xor']} swap={result['swap']} "
                    f"words={len(words)} ovf={overflows}"
                )
            time.sleep(BURST_IDLE_SEC)
    except KeyboardInterrupt:
        pass
    finally:
        replay.stop(0)
        ofdm_rx.set_start(False)

    print(
        f"SUMMARY: {locked}/{nburst} bursts BER 0, "
        f"total RX overflows={total_overflows}"
    )
    return 0 if nburst and locked == nburst and total_overflows == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
