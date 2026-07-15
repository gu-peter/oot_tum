"""Shared constants and bit helpers for the current SSR2 streaming OFDM image.

All constants are loaded from ``ofdm_config.yaml`` (next to this file) at
import time and exposed as module attributes.

This module intentionally contains no graph construction or burst-mode test
logic. ``txrx_replay_cycle.py`` is the authoritative hardware application.
"""

import os

import numpy as np
import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_YAML = os.path.join(_HERE, "ofdm_config.yaml")
with open(CONFIG_YAML) as _f:
    CONFIG = yaml.safe_load(_f)

DEVICE_ARGS = ", ".join(
    f"{key}={value}" for key, value in CONFIG["device"]["args"].items()
)
RATE = float(CONFIG["device"]["rate"])

FREQ = float(CONFIG["rf"]["freq"])
TX_GAIN = CONFIG["rf"]["tx_gain"]
RX_GAIN = CONFIG["rf"]["rx_gain"]

PAYLOAD_HEX = os.path.join(_HERE, CONFIG["payload_hex"])

NUM_TX_SAMPS = int(CONFIG["frame"]["num_tx_samps"])
NUM_RX_SAMPS = int(CONFIG["frame"]["num_rx_samps"])
DIBITS_PER_WORD = int(CONFIG["frame"]["dibits_per_word"])

SPP_TX = int(CONFIG["stream"]["spp_tx"])
SPP_RX = int(CONFIG["stream"]["spp_rx"])


def load_dibits(path):
    """Load one hexadecimal dibit (0..3) per line."""
    return (
        np.loadtxt(path, dtype=np.uint8, converters={0: lambda s: int(s, 16)})
        .reshape(-1)
        & 3
    )


def half_swap(words):
    """Swap the 16-bit halves between UHD sc16 CPU and item32 wire layouts."""
    words = np.asarray(words, dtype=np.uint32)
    return (
        ((words & 0x0000FFFF) << 16) | ((words >> 16) & 0x0000FFFF)
    ).astype(np.uint32)


def unpack_words_to_dibits(words):
    """Unpack the RX block's continuous, MSB-first 16-dibit output words."""
    words = half_swap(words)
    dibits = np.empty((len(words), DIBITS_PER_WORD), dtype=np.uint8)
    for position in range(DIBITS_PER_WORD):
        dibits[:, position] = (words >> (30 - 2 * position)) & 3
    return dibits.reshape(-1)


def dibits_to_bits(dibits):
    """Expand dibits to the original message-bit order."""
    dibits = np.asarray(dibits, dtype=np.uint8)
    bits = np.empty(2 * len(dibits), dtype=np.uint8)
    bits[0::2] = dibits & 1
    bits[1::2] = (dibits >> 1) & 1
    return bits


def transform_dibits(dibits, xor_constant, swap):
    """Apply one candidate QPSK phase/conjugation ambiguity transform."""
    dibits = np.asarray(dibits, dtype=np.uint8)
    bit0 = dibits & 1
    bit1 = (dibits >> 1) & 1
    if swap:
        bit0, bit1 = bit1, bit0
    bit0 = bit0 ^ (xor_constant & 1)
    bit1 = bit1 ^ ((xor_constant >> 1) & 1)
    return (bit0 | (bit1 << 1)).astype(np.uint8)


def align_and_score(recovered, golden):
    """Find frame alignment and the best of eight QPSK ambiguity transforms."""
    frame_length = len(golden)
    if len(recovered) < frame_length:
        return None

    golden_bits = dibits_to_bits(golden)
    best = None
    for offset in range(len(recovered) - frame_length + 1):
        segment = recovered[offset : offset + frame_length]
        for xor_constant in range(4):
            for swap in (False, True):
                transformed = transform_dibits(segment, xor_constant, swap)
                errors = int(
                    np.count_nonzero(dibits_to_bits(transformed) != golden_bits)
                )
                if best is None or errors < best[3]:
                    best = (
                        offset,
                        xor_constant,
                        swap,
                        errors,
                        len(golden_bits),
                    )
                    if errors == 0:
                        return best
    return best
