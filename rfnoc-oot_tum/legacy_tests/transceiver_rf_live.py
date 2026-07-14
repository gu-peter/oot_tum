#!/usr/bin/env python3
#
# Copyright 2026 Ettus Research, a National Instruments Brand
#
# SPDX-License-Identifier: GPL-3.0-or-later
#
"""Continuous RF-cable loopback for the COMBINED ofdm_tx_sl + ofdm_rx_sl image,
with a LIVE plot of transmitted vs recovered payload bits.

Unlike transceiver_txrx.py (which used the radio's *digital* loopback via
poke 0x1000), this script sends the OFDM waveform out the radio's TX port, over a
physical RF cable, and back into the RX port -- so the whole analog/RF chain is in
the path:

    Host payload (dibits) -> Ofdm_tx_sl#0 -> Radio#0 TX (RF A:0)
                                                            |
                                                       [RF cable A:0 -> B:0]
                                                            v
    Host payload (dibits) <- Ofdm_rx_sl#0 <- Radio#1 RX (RF B:0)

    (SPLIT topology: TX and RX on SEPARATE radio blocks so the RX-to-host drain does
    not starve TX -- see build_graph and the icore yml.)

No register poking is used to close the loop -- the cable is the loop. The radio is
configured for real transmit/receive (center frequency + gains).

IMPORTANT hardware behavior (measured -- see memory ofdm-rx-sl-lock-window):
ofdm_rx_sl is a ONE-SHOT synchronizer. After a clean TX start it recovers ~321
frames at BER 0, then loses lock for good and will NOT re-acquire on a free-running
stream. Frames stream at ~13k/s, so that clean window lasts only ~25 ms.

Mode: CONTINUOUS TX, TRUTHFUL RX.
  * the TX feeder transmits continuously out the cable;
  * right after the clean TX start we grab 2x the waveform length (ROLL_FRAMES=2
    frames) -- capturing 2x guarantees one COMPLETE waveform regardless of phase, so
    it is recovered 100% (BER 0). That clean waveform is the top plot (golden vs
    recovered bits + bit-error map);
  * a CAPTURE WORKER thread then keeps draining the same continuous stream into a
    host rolling buffer (RX offloaded to the buffer, decoupled from the plot as
    suggested); the MAIN thread renders a live BER-over-time trace from it. Because
    ofdm_rx is one-shot, that live BER climbs to ~0.5 once the brief lock is past --
    shown faithfully. Restart the script to re-lock.

Close the plot window (or Ctrl-C) to stop.

Run with (UHD must find the OOT block controllers; on this host the bindings are not
on the default path, so set both):
    export PYTHONPATH=/usr/local/lib/python3.10/site-packages
    export UHD_MODULE_PATH=/usr/local/lib/librfnoc-oot_tum.so
    /usr/bin/python3 transceiver_rf_live.py           # live plot
    /usr/bin/python3 transceiver_rf_live.py --no-plot  # headless BER/underflow status
"""

import os
import sys
import threading
import time

import numpy as np
import uhd

from rfnoc_oot_tum import OfdmTxSlBlockControl, OfdmRxSlBlockControl


# --- Configuration ---
DEVICE_ARGS = ("addr=10.157.161.243, master_clock_rate=250e6, "
               "num_recv_frames=4096, recv_frame_size=1472, recv_buff_size=50000000, "
               "num_send_frames=4096, send_frame_size=8000, send_buff_size=50000000")
RATE = 250e6  # radio sample rate; == master_clock_rate so the DUC/DDC ratio is 1

# RF chain: the signal travels TX port -> cable -> RX port (no digital loopback).
FREQ = 1.5e9    # Hz, applied to both TX and RX
TX_GAIN = 15    # dB
RX_GAIN = 25    # dB  (a direct/low-loss cable easily OVERLOADS the ADC at high gain
                #      -> clipping -> wrong bits. Start low; raise only if SNR is poor.)
TX_ANT = None   # e.g. "TX/RX0"; None = leave the radio's default TX antenna
RX_ANT = None   # e.g. "RX1";    None = leave the radio's default RX antenna

_HERE = os.path.dirname(os.path.abspath(__file__))
PAYLOAD_HEX = os.path.join(_HERE, "ofdm_tx_input.hex")   # QPSK dibits 0..3 (sent + expected)

NUM_TX_SAMPS = 4560   # QPSK dibits in one frame (20 data syms * 228)
NUM_RX_SAMPS = 8960   # sc16 samples in one OFDM frame waveform (28 syms * 320)
DIBITS_PER_WORD = 16  # dibits packed per 32-bit payload item
WORDS_PER_FRAME = (NUM_TX_SAMPS + DIBITS_PER_WORD - 1) // DIBITS_PER_WORD  # 285

# OFDM frame geometry (for prints only).
FFT_LEN = 256
CP_LEN = 64
N_SYMS = 28
SAMP_PER_SYM = FFT_LEN + CP_LEN  # 320

SPP_TX = 1024   # payload words per packet into ofdm_tx
SPP_RX = 1024   # payload words per packet out of ofdm_rx

# Frames sent per tx_streamer.send() call. Bigger batches mean fewer (but larger)
# feeder iterations -> less Python/GIL overhead per word. Keeps the radio TX fed.
# Large batch is important: with the OS socket send buffer capped (~2.5 MB) the
# feeder must hand UHD big chunks so the transport stays full between GIL turns.
FEED_FRAMES = 32

# Seconds to keep feeding payload with TX DISABLED before enabling it, so the deep
# (64 ms) NoC-shell input FIFO fills completely. txPayloadReady only reflects the
# core's 1-frame FIFO, so without this the deep FIFO is ~empty at enable and gives
# no jitter buffer. Pre-filled, it rides through host (Python GC) feed gaps so the
# radio is never starved -> gap-free TX -> the one-shot RX holds lock.
PREFILL_SEC = 0.3

# In-FPGA payload-loop mode. When True, the block captures one frame of payload and
# then replays it inside the FPGA forever -- the host stops feeding entirely, so
# there is NO feed jitter, no TX underflow, and the one-shot receiver holds lock
# indefinitely (the waveform is the periodic repetition of the captured frame).
# This is the gap-free continuous path. Set False for normal (changing-data)
# streaming straight from the host.
LOOP_MODE = os.environ.get("LOOP_MODE", "1") != "0"

# If >0, after the clean start grab this many CONTIGUOUS frames in one capture and
# report per-frame BER -- a bounded sustained-lock check that avoids the continuous
# RX-to-host transport contention. 0 disables it.
DIAG_FRAMES = 0

# Frames pulled per rx_streamer.recv() call in the rolling-capture worker. Recving
# many frames per call (instead of one) cuts the worker's Python/recv/lock rate by
# this factor, so it stops stealing the GIL from the TX feeder -- the contention
# that was starving the TX feed and punching underflows on hardware.
RECV_CHUNK_FRAMES = 16

# ---------------------------------------------------------------------------
# BURST-RX mode (single-device sustained monitor).
# ---------------------------------------------------------------------------
# The on-chip wall: a CONTINUOUS RX-to-host drain congests the one device's RFNoC
# crossbar and starves the co-located ofdm_tx->radio path (TX underflows ~82/s while
# the drain runs, ~1/s when it idles). The fix that fits a single device: do NOT
# drain continuously. Instead pull SHORT bounded bursts on a duty cycle so the
# crossbar is free for TX between grabs.
#
# Because ofdm_rx is one-shot, each burst is a fresh acquisition: re-arm the RX
# (set_start False->True resets the synchronizer), then issue a num_samps_and_done
# stream command so the radio streams EXACTLY one burst and then STOPS (no overflow
# build-up, no crossbar traffic during the idle gap). The gap-free in-FPGA TX loop
# keeps a clean waveform on air the whole time, so every burst re-locks at BER 0.
# The result is a continuously-updating (a few Hz) live BER that should stay ~0.
# Default OFF for the SPLIT topology: with RX on a separate radio (radio1) the
# continuous RX-to-host drain does NOT starve TX (it actually helps -- HW pre-test),
# so continuous RX is the path to validate. Set BURST_MODE=1 to use the burst monitor
# (only needed on the single-radio image where TX+RX share radio0).
BURST_MODE = os.environ.get("BURST_MODE", "0") != "0"
BURST_FRAMES = 2        # frames per burst; 2x the waveform => one full frame at some
                        # phase regardless of where the burst starts => 100% capture
BURST_IDLE_SEC = 0.20   # idle between bursts: radio RX stopped, crossbar free for TX
BURST_REARM = True      # re-arm the one-shot RX (set_start False->True) each burst
BURST_ARM_SEC = 0.03    # settle time after re-arm for the demod to acquire before grab

# CONTINUOUS-TX, TRUTHFUL-RX mode: TX transmits continuously after one clean start;
# RX is drained continuously into a host rolling buffer by a worker thread and the
# plot renders the live truth. NOTE (measured -- see memory ofdm-rx-sl-lock-window):
# ofdm_rx_sl is a one-shot synchronizer, so after ~1.5 s the receiver loses lock and
# the recovered bits become noise (BER ~0.5). That is shown faithfully -- the BER-vs-
# time trace captures the lock -> loss transition. Restart the script to re-lock.
ROLL_FRAMES = 2         # keep 2x the waveform length: with a 2-frame window a full
                        # frame is always present at exactly one phase, so the aligner
                        # can recover one complete waveform 100% regardless of where
                        # the rolling buffer happens to start.
BER_HISTORY_SEC = 60.0  # seconds of BER history to show in the lower plot

PLOT_PERIOD = 0.3   # seconds between live plot refreshes (blit + time.sleep; sleep
                    # releases the GIL so the capture worker is never starved)
RELOCK_BER = 0.25   # search all 8 QPSK transforms again if a fixed-lock BER exceeds this


# ---------------------------------------------------------------------------
# Payload pack/unpack -- identical to transceiver_txrx.py so the TX feed and RX
# recovery use the same 16-dibit/word + sc16 half-swap convention.
# ---------------------------------------------------------------------------
def load_dibits(path):
    """Load the golden payload dibits (one hex byte 0..3 per line)."""
    return (np.loadtxt(path, dtype=np.uint8,
                       converters={0: lambda s: int(s, 16)}).reshape(-1) & 3)


def half_swap(words):
    """Swap the two 16-bit halves of each 32-bit word (sc16 CPU <-> item32 wire)."""
    w = np.asarray(words, dtype=np.uint32)
    return (((w & 0x0000FFFF) << 16) | ((w >> 16) & 0x0000FFFF)).astype(np.uint32)


def pack_dibits_to_words(payload):
    """Pack per-dibit payload (0..3) into the 32-bit sc16 items ofdm_tx consumes.

    16 dibits/word (dibit p in bits [2*p +: 2]), then pre-swap the 16-bit halves
    to cancel UHD's sc16 (I<<16)|Q packing. Mirrors transceiver_txrx.py exactly.
    """
    d = (np.asarray(payload).reshape(-1) & 3).astype(np.uint32)
    if len(d) % NUM_TX_SAMPS != 0:
        raise ValueError(f"payload length {len(d)} not a multiple of one frame "
                         f"({NUM_TX_SAMPS})")
    words = []
    for f in range(len(d) // NUM_TX_SAMPS):
        frame = d[f * NUM_TX_SAMPS:(f + 1) * NUM_TX_SAMPS]
        pad = (-len(frame)) % DIBITS_PER_WORD
        frame = np.concatenate([frame, np.zeros(pad, dtype=np.uint32)])
        cols = frame.reshape(-1, DIBITS_PER_WORD)
        w = np.zeros(cols.shape[0], dtype=np.uint32)
        for p in range(DIBITS_PER_WORD):
            w |= (cols[:, p] & 3) << (2 * p)
        words.append(w)
    out = np.concatenate(words).astype(np.uint32)
    return ((out & 0x0000FFFF) << 16) | ((out >> 16) & 0x0000FFFF)


def unpack_words_to_dibits(words):
    """Inverse of pack: un-swap sc16 halves, then extract dibit p from bits [2*p +: 2]."""
    w = half_swap(words)
    d = np.empty((len(w), DIBITS_PER_WORD), dtype=np.uint8)
    for p in range(DIBITS_PER_WORD):
        d[:, p] = (w >> (2 * p)) & 3
    return d.reshape(-1)


def dibits_to_bits(d):
    """Dibit array (0..3) -> message bits (bit0 = dibit&1, bit1 = dibit>>1)."""
    d = np.asarray(d, dtype=np.uint8)
    out = np.empty(2 * len(d), dtype=np.uint8)
    out[0::2] = d & 1
    out[1::2] = (d >> 1) & 1
    return out


def transform_dibits(d, xor_c, swap):
    """Apply one of the 8 QPSK-ambiguity transforms (rotation / I-Q swap).

    Works elementwise on arrays of any shape, so it can be applied to a whole
    sliding-window matrix at once.
    """
    d = np.asarray(d, dtype=np.uint8)
    b0 = d & 1
    b1 = (d >> 1) & 1
    if swap:
        b0, b1 = b1, b0
    b0 = b0 ^ (xor_c & 1)
    b1 = b1 ^ ((xor_c >> 1) & 1)
    return (b0 | (b1 << 1)).astype(np.uint8)


def align_fast(recovered, golden, fixed=None):
    """Vectorized slide of the golden frame across the recovered dibit stream.

    Uses a sliding-window view so every offset is scored in a few array ops --
    fast enough to run every live refresh. If ``fixed=(xor, swap)`` is given only
    that single QPSK transform is tried (the cheap path once we have lock);
    otherwise all 8 ambiguity transforms are searched (the initial lock / relock).

    Returns (offset, xor_c, swap, n_bit_err, n_bits) of the best match, or None if
    there are not yet enough recovered dibits for one golden frame.
    """
    L = len(golden)
    rec = np.asarray(recovered, dtype=np.uint8)
    if len(rec) < L:
        return None
    sw = np.lib.stride_tricks.sliding_window_view(rec, L)  # (n_off, L)
    g0 = (golden & 1).astype(np.uint8)
    g1 = ((golden >> 1) & 1).astype(np.uint8)
    n_bits = 2 * L
    combos = ([fixed] if fixed is not None
              else [(x, s) for x in range(4) for s in (False, True)])
    best = None
    for (xor_c, swap) in combos:
        t = transform_dibits(sw, xor_c, swap)            # (n_off, L)
        b0 = t & 1
        b1 = (t >> 1) & 1
        errs = (np.count_nonzero(b0 != g0, axis=1)
                + np.count_nonzero(b1 != g1, axis=1))
        off = int(np.argmin(errs))
        e = int(errs[off])
        if best is None or e < best[3]:
            best = (off, xor_c, swap, e, n_bits)
    return best


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------
def build_graph():
    """SPLIT topology (TX and RX on SEPARATE radio blocks / RFDC tiles):
        tx_streamer -> ofdm_tx -> radio0(RF A:0) TX --[RF cable A:0->B:0]-->
        radio1(RF B:0) RX -> ofdm_rx -> rx_streamer
    Putting RX on radio1 stops the continuous RX-to-host drain from starving the
    ofdm_tx->radio0 TX path (HW pre-test: ~15x fewer TX underflows)."""
    graph = uhd.rfnoc.RfnocGraph(DEVICE_ARGS)

    sa_tx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_tx.args = f"spp={SPP_TX}"
    tx_streamer = graph.create_tx_streamer(1, sa_tx)

    sa_rx = uhd.usrp.StreamArgs("sc16", "sc16")
    sa_rx.args = f"spp={SPP_RX}"
    rx_streamer = graph.create_rx_streamer(1, sa_rx)

    ofdm_tx = OfdmTxSlBlockControl(graph.get_block("0/Ofdm_tx_sl#0"))
    ofdm_rx = OfdmRxSlBlockControl(graph.get_block("0/Ofdm_rx_sl#0"))
    radio_tx = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#0"))  # RF A -> TX
    radio_rx = uhd.rfnoc.RadioControl(graph.get_block("0/Radio#1"))  # RF B -> RX

    # host -> ofdm_tx (input)
    graph.connect(tx_streamer, 0, ofdm_tx.get_unique_id(), 0)
    # ofdm_tx -> radio0 TX (static image hop). connect_through_blocks registers
    # the path so properties/actions propagate along it.
    uhd.rfnoc.connect_through_blocks(
        graph, ofdm_tx.get_unique_id(), 0, radio_tx.get_unique_id(), 0)
    # radio1 RX -> ofdm_rx (static image hop). REQUIRED: without this the rx
    # streamer's stream command cannot reach the radio ("no neighbour found").
    uhd.rfnoc.connect_through_blocks(
        graph, radio_rx.get_unique_id(), 0, ofdm_rx.get_unique_id(), 0)
    # ofdm_rx -> host (output)
    graph.connect(ofdm_rx.get_unique_id(), 0, rx_streamer, 0)

    graph.commit()

    radio_tx.set_rate(RATE)
    radio_rx.set_rate(RATE)
    radio_rx.set_properties(f"spp={SPP_RX}", 0)

    # Real RF over the A:0 -> B:0 cable -- NO digital loopback (different radios).
    radio_tx.poke32(0x1000, 0)  # digital loopback OFF on the TX radio
    radio_tx.set_tx_frequency(FREQ, 0)
    radio_rx.set_rx_frequency(FREQ, 0)
    radio_tx.set_tx_gain(TX_GAIN, 0)
    radio_rx.set_rx_gain(RX_GAIN, 0)
    if TX_ANT is not None:
        radio_tx.set_tx_antenna(TX_ANT, 0)
    if RX_ANT is not None:
        radio_rx.set_rx_antenna(RX_ANT, 0)
    print(f"RF SPLIT: TX radio0 RF A:0  freq={radio_tx.get_tx_frequency(0)/1e6:.3f} MHz "
          f"ant={radio_tx.get_tx_antenna(0)} | RX radio1 RF B:0 "
          f"freq={radio_rx.get_rx_frequency(0)/1e6:.3f} MHz ant={radio_rx.get_rx_antenna(0)}")

    return graph, tx_streamer, rx_streamer, ofdm_tx, ofdm_rx, radio_tx


def _start_tx_feeder(tx_streamer, data_in, stop_evt):
    """Continuously stream the golden frame so ofdm_tx emits a periodic waveform.

    ofdm_tx's input FIFO holds ~one frame, so we send whole frames back-to-back in
    one open burst (SOB on the first, EOB only on stop); tx_streamer.send
    backpressures, self-pacing to the block's consumption rate. Daemon thread until
    stop_evt is set. Mirrors transceiver_txrx.py's _start_tx_feeder.
    """
    def loop():
        md = uhd.types.TXMetadata()
        md.has_time_spec = False
        first = True
        while not stop_evt.is_set():
            md.start_of_burst = first
            md.end_of_burst = False
            try:
                tx_streamer.send(data_in, md, timeout=1.0)
            except Exception:
                break
            first = False
        md.start_of_burst = False
        md.end_of_burst = True
        try:
            tx_streamer.send(data_in[:, :0], md, timeout=1.0)
        except Exception:
            pass

    t = threading.Thread(target=loop, daemon=True)
    t.start()
    return t


def _wait_loop_captured(ofdm_tx, timeout=5.0):
    """Wait until the FPGA payload loop reports that one full frame is stored.

    Older installed block-controller modules may not expose get_loop_captured()
    yet; in that case fall back to the legacy txPayloadReady-low observation.
    """
    deadline = time.time() + timeout
    try:
        while time.time() < deadline:
            if ofdm_tx.get_loop_captured():
                return True
            time.sleep(0.001)
        return False
    except AttributeError:
        while time.time() < deadline and ofdm_tx.get_tx_payload_ready():
            time.sleep(0.001)
        return not ofdm_tx.get_tx_payload_ready()


def _align_best(recovered, golden, lock=None):
    """Align one golden frame against a captured stream over the 8 QPSK transforms.

    Returns (best, lock); best = align_fast tuple (off, xor, swap, n_err, n_bits) or
    None. ``lock`` carries (xor, swap) so a follow-up call can do the cheap single-
    transform search, re-searching all 8 only when BER exceeds RELOCK_BER.
    """
    best = None
    if lock is not None:
        best = align_fast(recovered, golden, fixed=lock)
        if best is not None and best[3] / best[4] > RELOCK_BER:
            lock = None
    if lock is None:
        best = align_fast(recovered, golden, fixed=None)
        if best is not None:
            lock = (best[1], best[2])
    return best, lock


class RollingCapture:
    """Continuously drain recovered payload into a host rolling buffer (worker thread).

    RX is offloaded into the buffer here so the (main-thread) plot reads it without
    ever stalling the receive path -- the capture/plot decoupling requested. Keeps
    only the latest ROLL_FRAMES frames; the main thread takes a snapshot copy.
    """

    def __init__(self, rx_streamer):
        self.rx = rx_streamer
        self.cap_words = ROLL_FRAMES * WORDS_PER_FRAME
        self._lock = threading.Lock()
        self._buf = np.zeros(0, dtype=np.uint32)
        self.total = 0
        self.overflows = 0
        self._stop = threading.Event()
        self._thread = None

    def start(self, issue_cmd=True):
        if issue_cmd:
            cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
            cmd.stream_now = True
            self.rx.issue_stream_cmd(cmd)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        md = uhd.types.RXMetadata()
        # Recv many frames per call -> ~RECV_CHUNK_FRAMES fewer Python/recv/lock
        # turns, so this worker no longer starves the TX feeder of the GIL.
        chunk = np.zeros((1, RECV_CHUNK_FRAMES * WORDS_PER_FRAME), dtype=np.uint32)
        while not self._stop.is_set():
            try:
                n = self.rx.recv(chunk, md, timeout=1.0)
            except Exception:
                # Robust: a transient transport error must NOT kill the worker
                # (that froze the live view at ~11 s). Keep draining.
                continue
            if "overflow" in str(md.error_code).lower():
                self.overflows += 1
            if n <= 0:
                continue
            with self._lock:
                # Keep only the latest cap_words; bounded copy, no unbounded growth.
                if n >= self.cap_words:
                    self._buf = chunk[0, n - self.cap_words:n].copy()
                else:
                    self._buf = np.concatenate(
                        [self._buf, chunk[0, :n]])[-self.cap_words:]
                self.total += n

    def snapshot(self):
        with self._lock:
            return self._buf.copy(), self.total, self.overflows

    def stop(self):
        self._stop.set()
        sm = getattr(uhd.types.StreamMode, "stop_cont",
                     getattr(uhd.types.StreamMode, "stop_continuous", None))
        if sm is not None:
            try:
                self.rx.issue_stream_cmd(uhd.types.StreamCMD(sm))
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=3.0)


def _eval_latest(buf, golden, lock):
    """Align the latest rolling buffer and return (best, lock, recovered_bits, ber)."""
    rec = unpack_words_to_dibits(buf)
    best, lock = _align_best(rec, golden, lock)
    if best is None:
        return None, lock, None, None
    off, xc, sw, err, nb = best
    seg = transform_dibits(rec[off:off + len(golden)], xc, sw)
    return best, lock, dibits_to_bits(seg), err / nb


def _grab_contiguous(rx_streamer, nframes):
    """Grab nframes of payload contiguously (used for the clean 2x-waveform capture).

    Capturing 2x the waveform length guarantees one COMPLETE waveform is present at
    some phase regardless of where the grab starts, so it can be recovered 100%.
    """
    md = uhd.types.RXMetadata()
    capw = nframes * WORDS_PER_FRAME
    out = np.zeros((1, capw), dtype=np.uint32)
    got = 0
    while got < capw:
        n = rx_streamer.recv(out[:, got:], md, timeout=3.0)
        if "overflow" in str(md.error_code).lower() or n == 0:
            break
        got += n
    return out[0, :got]


def _burst_capture(rx_streamer, nframes, timeout=2.0):
    """Pull exactly nframes via a num_samps_and_done command, then the radio stops.

    Unlike start_cont, this makes the radio RX stream a single bounded burst and then
    HALT -- so during the idle between bursts there is no radio RX traffic on the
    crossbar to overflow or to starve the co-located TX. Returns the captured words.
    """
    capw = nframes * WORDS_PER_FRAME
    nd = getattr(uhd.types.StreamMode, "num_done",
                 getattr(uhd.types.StreamMode, "num_samps_and_done", None))
    cmd = uhd.types.StreamCMD(nd)
    cmd.num_samps = int(capw)
    cmd.stream_now = True
    rx_streamer.issue_stream_cmd(cmd)
    md = uhd.types.RXMetadata()
    out = np.zeros((1, capw), dtype=np.uint32)
    got = 0
    while got < capw:
        try:
            n = rx_streamer.recv(out[:, got:], md, timeout=timeout)
        except Exception:
            break
        if n <= 0:
            break
        got += n
        if "overflow" in str(md.error_code).lower():
            break
    return out[0, :got]


def _monitor_burst(rx_streamer, ofdm_rx, golden, show_plot=True, duration=None):
    """Periodic-burst single-device monitor: re-arm RX, grab a short bounded burst,
    report BER, idle (freeing the crossbar for TX), repeat.

    Each burst is a fresh one-shot acquisition over the gap-free in-FPGA TX loop, so
    every burst should recover at BER 0 -- a continuously-updating live BER that does
    NOT congest the transport (the wall the continuous-drain mode hit).
    """
    from collections import deque
    gbits = dibits_to_bits(golden)

    def one_burst():
        if BURST_REARM:
            ofdm_rx.set_start(False)
            time.sleep(0.002)
            ofdm_rx.set_freq_correction_en(True)
            ofdm_rx.set_start(True)
            time.sleep(BURST_ARM_SEC)   # let the demod acquire on the clean loop
        buf = _burst_capture(rx_streamer, BURST_FRAMES)
        best, _, bits, ber = _eval_latest(buf, golden, None)
        return best, bits, ber

    if not show_plot:
        print("Burst-RX monitor (single device): re-arm + bounded grab + idle, "
              "repeated. Ctrl-C to stop" + (f" (auto-stop {duration:.0f}s)." if duration else "."))
        t0 = time.time()
        n_ok = n_tot = 0
        while duration is None or (time.time() - t0) < duration:
            best, _, ber = one_burst()
            n_tot += 1
            t = time.time() - t0
            if best is None:
                line = "no lock this burst"
            else:
                if ber == 0.0:
                    n_ok += 1
                line = (f"{_state(ber):14s} BER={ber:.2e}  ({best[3]}/{best[4]})  "
                        f"clean {n_ok}/{n_tot}")
            print(f"\r[{t:6.1f}s] " + line.ljust(72), end="", flush=True)
            time.sleep(BURST_IDLE_SEC)
        print()
        return

    import matplotlib.pyplot as plt
    n_show = min(400, len(gbits))
    x = np.arange(n_show)
    plt.ion()
    fig, (axb, axt) = plt.subplots(2, 1, figsize=(14, 8))
    axb.step(x, gbits[:n_show], where="mid", label="golden (TX) bits")
    (l_rec,) = axb.step(x, np.full(n_show, 1.0) + 1.5, where="mid",
                        label="recovered (RX) bits  (+1.5 offset)")
    (l_err,) = axb.step(x, np.zeros(n_show), where="mid",
                        color="crimson", lw=0.8, alpha=0.7, label="bit error")
    axb.set_ylim(-0.5, 3.0)
    axb.set_yticks([0, 1, 1.5, 2.5])
    axb.set_yticklabels(["0", "1", "0", "1"])
    axb.set_xlabel("bit index (within one frame)")
    axb.legend(loc="upper right")
    axb.grid(True)
    btitle = axb.set_title("")

    (l_ber,) = axt.plot([], [], ".-", ms=3, color="navy")
    axt.set_ylim(-0.02, 0.55)
    axt.set_xlabel("time (s)")
    axt.set_ylabel("per-burst BER")
    axt.grid(True)
    ttitle = axt.set_title("")
    fig.tight_layout()

    print("Burst-RX live plot running. Close the window or Ctrl-C to stop.")
    t0 = time.time()
    hist = deque()
    n_ok = n_tot = 0
    while plt.fignum_exists(fig.number):
        best, bits, ber = one_burst()
        n_tot += 1
        t = time.time() - t0
        if best is not None:
            if ber == 0.0:
                n_ok += 1
            l_rec.set_ydata(bits[:n_show] + 1.5)
            l_err.set_ydata((gbits[:n_show] != bits[:n_show]).astype(int))
            btitle.set_text(f"latest burst: {_state(ber)}  BER={ber:.2e} "
                            f"({best[3]}/{best[4]})")
            hist.append((t, ber))
            while hist and hist[0][0] < t - BER_HISTORY_SEC:
                hist.popleft()
            l_ber.set_data([p[0] for p in hist], [p[1] for p in hist])
            axt.set_xlim(max(0.0, t - BER_HISTORY_SEC), max(BER_HISTORY_SEC, t))
            ttitle.set_text(f"burst-RX (single device): clean {n_ok}/{n_tot} bursts  "
                            f"latest BER={ber:.2e}  t={t:.0f}s")
        else:
            btitle.set_text("latest burst: no lock")
        try:
            plt.pause(BURST_IDLE_SEC)
        except Exception:
            break
    try:
        plt.ioff()
        plt.close("all")
    except Exception:
        pass


def _state(ber):
    """Human label for the live recovery state."""
    if ber is None:
        return "no lock"
    if ber == 0.0:
        return "LOCKED (BER 0)"
    if ber < 0.05:
        return "degraded"
    return "LOCK LOST"


def _monitor_plot(cap, golden, cref):
    """Live plot: TOP = golden vs the cleanly-captured recovered waveform (the 100%
    2x-length grab, BER 0) + bit-error map; BOTTOM = live BER-over-time from the
    continuous rolling buffer, which truthfully shows ofdm_rx losing lock (BER ->
    ~0.5) shortly after the initial acquisition.
    """
    import matplotlib.pyplot as plt
    from collections import deque

    gbits = dibits_to_bits(golden)
    n_show = min(400, len(gbits))
    x = np.arange(n_show)

    plt.ion()
    fig, (axb, axt) = plt.subplots(2, 1, figsize=(14, 8))
    axb.step(x, gbits[:n_show], where="mid", label="golden (TX) bits")
    rbits0 = cref["bits"] if cref["bits"] is not None else np.full(len(gbits), 1)
    axb.step(x, rbits0[:n_show] + 1.5, where="mid",
             label="recovered (RX) bits  (+1.5 offset)")
    axb.step(x, (gbits[:n_show] != rbits0[:n_show]).astype(int), where="mid",
             color="crimson", lw=0.8, alpha=0.7, label="bit error")
    axb.set_ylim(-0.5, 3.0)
    axb.set_yticks([0, 1, 1.5, 2.5])
    axb.set_yticklabels(["0", "1", "0", "1"])
    axb.set_xlabel("bit index (within one frame)")
    axb.legend(loc="upper right")
    axb.grid(True)
    if cref["best"] is not None:
        b = cref["best"]
        axb.set_title(f"recovered waveform captured at lock (2x-length grab = 100% of "
                      f"one waveform):  BER={cref['ber']:.2e} ({b[3]}/{b[4]})")
    else:
        axb.set_title("clean capture failed to align (receiver did not lock)")

    (l_ber,) = axt.plot([], [], ".-", ms=3, color="navy")
    axt.set_ylim(-0.02, 0.55)
    axt.set_xlabel("time (s)")
    axt.set_ylabel("live BER (continuous RX)")
    axt.grid(True)
    title = axt.set_title("")
    fig.tight_layout()

    print("Live plot running. Close the plot window or press Ctrl-C to stop.")
    t0 = time.time()
    hist = deque()
    lock = None
    while plt.fignum_exists(fig.number):
        buf, total, ovf = cap.snapshot()
        best, lock, _, ber = _eval_latest(buf, golden, lock)
        t = time.time() - t0
        if best is not None:
            hist.append((t, ber))
            while hist and hist[0][0] < t - BER_HISTORY_SEC:
                hist.popleft()
            l_ber.set_data([p[0] for p in hist], [p[1] for p in hist])
            axt.set_xlim(max(0.0, t - BER_HISTORY_SEC), max(BER_HISTORY_SEC, t))
            title.set_text(f"continuous RX (truthful): {_state(ber)}  live BER={ber:.2e}  "
                           f"frames~{total / WORDS_PER_FRAME:.0f}  RXoverflows={ovf}  "
                           f"t={t:.0f}s")
        try:
            plt.pause(PLOT_PERIOD)
        except Exception:
            break

    try:
        plt.ioff()
        plt.close("all")
    except Exception:
        pass


def _monitor_headless(cap, golden, cref, duration=None):
    """No-plot monitor: print the clean-capture BER once, then live BER each period."""
    if cref["best"] is not None:
        b = cref["best"]
        print(f"Clean 2x-waveform capture BER={cref['ber']:.2e} ({b[3]}/{b[4]}) "
              "(full waveform recovered).")
    print("Live (continuous, truthful) BER below. Ctrl-C to stop"
          + (f" (auto-stop after {duration:.0f}s)." if duration else "."))
    t0 = time.time()
    lock = None
    while duration is None or (time.time() - t0) < duration:
        buf, total, ovf = cap.snapshot()
        best, lock, _, ber = _eval_latest(buf, golden, lock)
        t = time.time() - t0
        if best is None:
            line = f"waiting...  frames~{total / WORDS_PER_FRAME:.0f}  RXoverflows={ovf}"
        else:
            line = (f"{_state(ber):14s} live BER={ber:.2e}  "
                    f"frames~{total / WORDS_PER_FRAME:7.0f}  RXoverflows={ovf}")
        print(f"\r[{t:6.1f}s] " + line.ljust(96), end="", flush=True)
        time.sleep(PLOT_PERIOD)
    print()


def run_live(tx_streamer, rx_streamer, ofdm_tx, ofdm_rx, radio, golden,
             show_plot=True, duration=None):
    """Continuous TX + continuous RX (rolling buffer) over the RF cable; truthful plot."""
    one_frame = pack_dibits_to_words(golden).astype(np.uint32)
    data_in = np.tile(one_frame, FEED_FRAMES).reshape(1, -1).astype(np.uint32)

    # Clean start so the receiver acquires lock: TX disabled while the FIFO fills,
    # arm RX, then enable TX on a clean frame boundary.
    ofdm_tx.set_enable(False)
    ofdm_rx.set_start(False)
    # Select in-FPGA payload-loop mode: the block captures one frame from the host
    # feed below, then replays it forever -> gap-free continuous TX, no host jitter.
    try:
        ofdm_tx.set_loop_enable(LOOP_MODE)
        print(f"payload loop mode: {'ON (in-FPGA replay)' if LOOP_MODE else 'off (host streaming)'}")
    except AttributeError:
        print("WARNING: set_loop_enable not in this image/module -- streaming mode")
    time.sleep(0.01)
    stop_evt = threading.Event()
    feeder = _start_tx_feeder(tx_streamer, data_in, stop_evt)
    if LOOP_MODE:
        loop_ready = _wait_loop_captured(ofdm_tx, timeout=5.0)
        print("ofdm_tx payload loop captured one full frame"
              if loop_ready else
              "payload loop did not report capture within 5 s; proceeding anyway")
    else:
        deadline = time.time() + 5.0
        while time.time() < deadline and ofdm_tx.get_tx_payload_ready():
            time.sleep(0.001)
        print("ofdm_tx input FIFO full (txPayloadReady low)"
              if not ofdm_tx.get_tx_payload_ready()
              else "FIFO did not report full within 5 s; proceeding anyway")

    sc = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
    sc.stream_now = True

    if LOOP_MODE:
        # CRITICAL ordering for a clean one-shot-RX lock: the FPGA has now captured
        # the frame, so take the host OUT of the path FIRST (stop the feeder), THEN
        # enable TX so the in-FPGA loop drives a gap-free stream from the very first
        # sample, let the core pipeline fill + a few clean frames pass, and only
        # THEN arm the RX. The receiver therefore acquires on an already-gap-free
        # waveform and never sees a startup underflow -> it stays locked.
        stop_evt.set()
        feeder.join(timeout=2.0)
        ofdm_tx.set_enable(True)
        print(f"ofdm_tx enable readback: {int(ofdm_tx.get_enable())} (expected 1); "
              "host feed stopped, in-FPGA loop driving TX")
        time.sleep(0.2)                 # pipeline fill + several clean frames on air
        if not BURST_MODE:
            ofdm_rx.set_freq_correction_en(True)
            ofdm_rx.set_start(True)      # arm RX on the now-gap-free stream
            time.sleep(0.02)
            rx_streamer.issue_stream_cmd(sc)
    elif not BURST_MODE:
        ofdm_rx.set_freq_correction_en(True)
        ofdm_rx.set_start(True)
        # Pre-fill the input FIFO (TX still disabled -> core does not drain) before
        # arming RX + enabling TX, then grab the brief clean window.
        time.sleep(PREFILL_SEC)
        rx_streamer.issue_stream_cmd(sc)
        ofdm_tx.set_enable(True)
        print(f"ofdm_tx enable readback: {int(ofdm_tx.get_enable())} (expected 1)")

    if BURST_MODE:
        print("Burst-RX mode: in-FPGA TX loop runs gap-free; RX is captured in short "
              "bounded bursts on a duty cycle so the crossbar stays free for TX "
              "between grabs (no continuous-drain contention).")
        try:
            _monitor_burst(rx_streamer, ofdm_rx, golden,
                           show_plot=show_plot, duration=duration)
        except KeyboardInterrupt:
            pass
        finally:
            ofdm_tx.set_enable(False)
            try:
                ofdm_tx.set_loop_enable(False)
            except AttributeError:
                pass
            stop_evt.set()
            feeder.join(timeout=2.0)
            ofdm_rx.set_start(False)
            print(f"\npeakInfo: count={ofdm_rx.get_peak_count()} "
                  f"correlation={ofdm_rx.get_peak_correlation()} "
                  f"threshold={ofdm_rx.get_peak_threshold()} "
                  f"tOffset={ofdm_rx.get_peak_toffset()} "
                  f"fOffset={ofdm_rx.get_peak_foffset()}")
        return

    clean = _grab_contiguous(rx_streamer, ROLL_FRAMES)   # 2x waveform = 100% capture
    cref_best, _, cref_bits, cref_ber = _eval_latest(clean, golden, None)
    cref = {"bits": cref_bits, "ber": cref_ber, "best": cref_best}
    if cref_best is not None:
        print(f"Clean 2x-waveform capture: recovered BER={cref_ber:.2e} "
              f"({cref_best[3]}/{cref_best[4]}) -- one full waveform captured 100%")
    else:
        print("Clean capture failed to align (did the receiver lock?)")

    # SUSTAINED-LOCK diagnostic: grab a long CONTIGUOUS capture (one recv burst, no
    # continuous rolling) and report per-frame BER. This isolates whether the
    # in-FPGA loop keeps the receiver locked across many frames, separate from the
    # continuous-RX-to-host transport contention that the live monitor below incurs.
    if DIAG_FRAMES > 0:
        big = _grab_contiguous(rx_streamer, DIAG_FRAMES)
        rec = unpack_words_to_dibits(big)
        best = align_fast(rec, golden, fixed=None)
        if best is None:
            print(f"DIAG: could not align {DIAG_FRAMES}-frame capture")
        else:
            off, xc, sw, _, _ = best
            gd = len(golden)
            nfr = (len(rec) - off) // gd
            bad = 0
            for k in range(nfr):
                seg = transform_dibits(rec[off + k*gd: off + (k+1)*gd], xc, sw)
                gb = dibits_to_bits(golden)
                sb = dibits_to_bits(seg)
                e = int(np.count_nonzero(gb != sb))
                if e: bad += 1
            print(f"DIAG sustained: {nfr} contiguous frames, {bad} with errors "
                  f"({'ALL BER 0 -- lock held' if bad==0 else 'lock broke mid-capture'})")

    # Keep draining the SAME stream into the rolling buffer for the live (truthful)
    # BER-over-time view: ofdm_rx is one-shot, so the live BER climbs to ~0.5 within
    # tens of ms of the initial lock. Restart the script to re-lock.
    cap = RollingCapture(rx_streamer)
    cap.start(issue_cmd=False)
    if LOOP_MODE:
        # Feeder was already stopped before enable; TX is driven purely by the
        # in-FPGA loop now, so the live BER should stay 0 for the whole run.
        print("Continuous TX on (in-FPGA loop, host feed stopped); live BER should stay 0.")
    else:
        print("Continuous TX on; RX rolling buffer live (truthful BER-over-time).")

    try:
        if show_plot:
            _monitor_plot(cap, golden, cref)
        else:
            _monitor_headless(cap, golden, cref, duration)
    except KeyboardInterrupt:
        pass
    finally:
        cap.stop()
        ofdm_tx.set_enable(False)
        try:
            ofdm_tx.set_loop_enable(False)
        except AttributeError:
            pass
        stop_evt.set()
        feeder.join(timeout=2.0)
        ofdm_rx.set_start(False)
        print(f"\npeakInfo: count={ofdm_rx.get_peak_count()} "
              f"correlation={ofdm_rx.get_peak_correlation()} "
              f"threshold={ofdm_rx.get_peak_threshold()} "
              f"tOffset={ofdm_rx.get_peak_toffset()} "
              f"fOffset={ofdm_rx.get_peak_foffset()}")


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--no-plot", action="store_true",
                        help="run headless (no matplotlib); print the acquisition "
                             "BER/lock status line each refresh.")
    parser.add_argument("--duration", type=float, default=None,
                        help="seconds to run before auto-stopping (default: until "
                             "Ctrl-C / plot window closed)")
    args = parser.parse_args()

    # Give background threads frequent scheduler slices.
    sys.setswitchinterval(0.0005)

    golden = load_dibits(PAYLOAD_HEX)[:NUM_TX_SAMPS]
    print(f"Loaded golden payload = {len(golden)} dibits (1 frame)")

    graph, tx_streamer, rx_streamer, ofdm_tx, ofdm_rx, radio = build_graph()
    run_live(tx_streamer, rx_streamer, ofdm_tx, ofdm_rx, radio, golden,
             show_plot=not args.no_plot, duration=args.duration)


if __name__ == "__main__":
    main()
