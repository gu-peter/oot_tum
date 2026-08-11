# RFNoC OFDM transceiver

This project implements a 4096-point OFDM transmitter and receiver for the
USRP X440. The current image is
`usrp_x440_fpga_X4_400_ofdm_txrx_a0` at 491.52 MS/s on RF A:0.

## Current streaming architecture

[`txrx_replay_cycle.py`](txrx_replay_cycle.py) is the authoritative hardware
application.

```text
Host payload -> ofdm_tx_sl -> Replay DRAM -> Radio TX -> RF cable
Host BER     <- ofdm_rx_sl <- Radio RX     <- RF cable
```

The transmitter generates a waveform once and records it in Replay DRAM.
Replay then repeats it continuously at 491.52 MS/s. The receiver consumes two
samples per 250 MHz clock, so it processes the 491.52 MS/s radio stream in real
time. A dedicated host thread drains recovered payload continuously.

Normal operation is gap-free:

- Replay is started once with repeat enabled.
- RX is started once with `StreamMode.start_cont`.
- There are no timed plays, `num_done` captures, re-arm pulses, or host-paced
  bursts.
- Digital loopback is off unless `DIGITAL_LOOPBACK=1` is explicitly set.

## Frame and clock summary

| Quantity | Value |
|---|---:|
| FFT / cyclic prefix | 4096 / 280 samples |
| Symbols per frame | 14: 1 sync, 4 reference, 9 data |
| Samples per frame | 61,264 |
| Payload per frame | 29,700 dibits = 59,400 bits |
| Radio frame time | 124.64 µs |
| Frame throughput | about 8,023 frames/s |
| Radio / master clock | 491.52 MHz |
| OFDM datapath clock | 250 MHz |
| CHDR bus | 200 MHz, 128 bit |

Recovered payload is a continuous stream packed as 16 dibits per 32-bit word.
Frame boundaries do not necessarily align to output words.

## TX and Replay

The TX block packetizes 112 samples per packet. This value divides 61,264, is
aligned to the four-sample CHDR beat, and stays safely below Replay's packet
buffer limit. Other packet sizes previously caused partial packets or recorded
padding samples.

One `sc16` sample occupies four bytes:

```text
one frame   = 61,264 * 4 = 245,056 bytes
three frames                 = 735,168 bytes
```

Therefore `Replay record fullness: 735168/735168` means that all three TX
frames reached DRAM successfully.

## RX streaming

The SSR2 receiver accepts two samples each 250 MHz clock, giving 500 MS/s of
processing capacity. This is slightly above the 491.52 MS/s input rate. Its
decoded payload is drained by a dedicated Python thread so BER calculation
cannot backpressure the FPGA. `PL_OVERFLOW` must remain zero.

The receiver is pipelined. A frame arrives every 124.64 µs; complete-frame
latency is roughly 249 µs, while steady-state throughput remains one frame per
124.64 µs.

## Registers

### `ofdm_rx_sl` byte addresses

| Address | Register | Meaning |
|---:|---|---|
| `0x00` | `START` | 1 enables the receiver; 0 resets it |
| `0x04` | `FREQ_CORR_EN` | Enable frequency correction |
| `0x08` | `PEAK_CORRELATION` | Last sync correlation |
| `0x0C` | `PEAK_THRESHOLD` | Last sync threshold |
| `0x10` | `PEAK_TOFFSET` | Timing offset |
| `0x14` | `PEAK_FOFFSET` | Frequency offset |
| `0x18` | `PEAK_COUNT` | Sync detections since reset |
| `0x1C` | `PL_OVERFLOW` | Sticky payload-FIFO overflow flag |

### `ofdm_tx_sl` word addresses

| Address | Register | Meaning |
|---:|---|---|
| 0 | `TX_PAYLOAD_READY` | Input can accept payload |
| 1 | `ENABLE` | Enable modulation |
| 2 | `LOOP_ENABLE` | Enable one-frame payload loop |
| 3 | `LOOP_CAPTURED` | Loop buffer contains a frame |

Radio register `0x1000 = 1` enables internal digital loopback and bypasses the
DAC, RF cable, and ADC.

## UHD 4.9 Installation Guide (Local Build)
 
Follow these steps to build and install the USRP Hardware Driver (UHD) version 4.9 from source, including the Python API bindings.
 
---
 
### Prerequisites / Cleanup
 
If an older or newer version of UHD (e.g., UHD 4.10) is already installed via APT, remove it first to avoid library conflicts:
 
```bash
sudo apt remove python3-uhd libuhd4.10.0
```
 
### 1. Clone the official UHD repository
```bash
git clone [https://github.com/EttusResearch/uhd](https://github.com/EttusResearch/uhd)
cd uhd
 
# Checkout version v4.9.0.0
git checkout v4.9.0.0
 
# Create and enter the build directory
cd host
mkdir build
cd build/
 
# Configure CMake with the Python API enabled
cmake -DENABLE_PYTHON_API=ON ..
 
# Compile using all available CPU cores
make -j$(nproc)
 
# Install globally and update dynamic linker bindings
sudo make install
sudo ldconfig
```
 
### 2. Configure Python Path
 
To allow Python to locate the UHD library, add the site-packages directory to your PYTHONPATH.
 
```bash
# Temporary (Current Terminal Session Only)
export PYTHONPATH=/usr/local/lib/python3.10/site-packages:$PYTHONPATH
 
# Permanent (Applies to all future sessions)
# Append the path to your ~/.bashrc file
echo 'export PYTHONPATH=/usr/local/lib/python3.10/site-packages:$PYTHONPATH' >> ~/.bashrc
 
# Reload bash configuration
source ~/.bashrc
``` 

## Run

From this directory:

```bash
/usr/bin/python3 txrx_replay_cycle.py --frames=3
```

`--frames` controls how many frames are stored in one repeating TX Replay
buffer. Without `--bursts`, the program runs until Ctrl-C. For compatibility,
`--bursts=N` means score `N` Replay-buffer periods; it does not create bursts.

Expected status includes:

```text
Replay repeat and continuous RX started
PL_OVERFLOW=0
BER 0.00e+00
PASS: gap-free device-side TX via replay, continuous RX
```

The continuous RF path has been validated for 90,000/90,000 bit-exact frames
with zero BER, zero metadata errors, and no payload overflow.

## Reference vectors

- [`ofdm_tx_input.hex`](ofdm_tx_input.hex): 29,700 payload dibits; required by
  the runtime test and TX/RX testbenches.
- [`ofdm_tx_expected.hex`](ofdm_tx_expected.hex): 61,264 expected IQ samples;
  used by the TX/RX testbenches.

Files beside the FPGA testbenches are symlinks to these two vectors.

## Project layout

- `rfnoc/fpga/oot_tum/`: FPGA blocks and testbenches
- `rfnoc/blocks/`: RFNoC block descriptions
- `icores/x440_X4_400_rfnoc_image_core_custom_ofdm_txrx_a0.yml`: current image
- `include/`, `lib/`, `python/`: block controllers and Python bindings
- [`ofdm_stream_utils.py`](ofdm_stream_utils.py): current frame and bit helpers
- [`diag_replay_continuous.py`](diag_replay_continuous.py): compact continuous
  path diagnostic
- [`transceiver_template.py`](transceiver_template.py): original UHD example
- [`legacy_tests/`](legacy_tests/README.md): scripts for old images and burst
  experiments; not the current architecture

## Adding an HDL Coder block

See [Adding an HDL Coder / Simulink IP Block](docs/adding_hdlcoder_block.md) for
the RFNoC integration workflow, including descriptors, wrapper integration,
image wiring, simulation, and the X440 bitstream build.

## Build

Configure the OOT module with the UHD FPGA source path, then build the registered
`x440_X4_400_rfnoc_image_core_custom_ofdm_txrx_a0` target. The active image YAML
is under `icores/`; generated artifacts are written below `build/`.
