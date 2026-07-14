# Adding an HDL Coder / Simulink IP Block to an RFNoC OOT Module

This guide describes how to integrate a Simulink/HDL Coder-generated IP core as a new RFNoC block inside an existing OOT module, and build a bitstream for the USRP X440.

---

## Concepts

| Term | Meaning |
|------|---------|
| **OOT Module** | The entire project/package (`rfnoc-oot-blocks`). Container for one or more blocks. |
| **RFNoC Block** | A single signal-processing node with defined AXI-Stream ports, a YAML descriptor, and FPGA HDL. |
| **NoC Shell** | Auto-generated RFNoC infrastructure wrapper (CDC FIFOs, CHDR framing). Do not edit. |
| **Block Wrapper** | `rfnoc_block_<name>.sv` — where you instantiate your IP and connect it to the NoC shell ports. |
| **Image Core** | `.yml` file that wires blocks together into a complete FPGA image. |
| **ce clock** | The block's processing clock, separate from the RFNoC transport clock (`rfnoc_chdr`). Required when your IP has its own clock input (`IPCORE_CLK`). |
| **CDC** | Clock Domain Crossing — handled automatically by the NoC shell when `clk_domain: ce` is set. |

---

## Prerequisites

- UHD installed (system or from source)
- `rfnoc_modtool` available (`uhd` Python package)
- Vivado installed and on `$PATH`
- HDL Coder IP core generated from Simulink (`ipcore/<name>/hdl/*.sv`)

---

## Step 1 — Identify Your IP Core Ports

Open the top-level HDL Coder module (e.g. `ofdm_tx.sv`) and note the port widths:

```systemverilog
module ofdm_tx (
    input  logic        IPCORE_CLK,
    input  logic        IPCORE_RESETN,
    input  logic [15:0] AXI4_Stream_Slave_TDATA,   // item_width = 16
    input  logic        AXI4_Stream_Slave_TVALID,
    output logic        AXI4_Stream_Slave_TREADY,
    output logic [31:0] AXI4_Stream_Master_TDATA,  // item_width = 32
    output logic        AXI4_Stream_Master_TVALID,
    output logic        AXI4_Stream_Master_TLAST,
    input  logic        AXI4_Stream_Master_TREADY
);
```

Key things to record:
- Input TDATA width → `item_width` for the input port
- Output TDATA width → `item_width` for the output port
- Whether the IP has its own clock (`IPCORE_CLK`) → need `ce` clock

---

## Step 2 — Run rfnoc_modtool

From the OOT module root:

```bash
rfnoc_modtool add <blockname>
```

Answer the prompts:

| Prompt | Answer |
|--------|--------|
| Additional clocks (e.g. `ce`) | `ce` — required when IP has `IPCORE_CLK` |
| Control clock domain | Enter (default: `rfnoc_chdr`) |
| Data clock domain | `ce` — so the NoC shell handles CDC automatically |
| Number of input ports | `1` (or as needed) |
| Number of output ports | `1` (or as needed) |

This generates `rfnoc/blocks/<blockname>.yml` and stops. **Do not re-run yet.**

---

## Step 3 — Edit the Block Descriptor YAML

Open `rfnoc/blocks/<blockname>.yml` and fix:

### 3.1 — `noc_id`
Pick a unique hex ID not used by any other block:
```yaml
noc_id: 0x0FD10000
```

### 3.2 — Input port
Set `item_width` to match input TDATA width. Use `s16` format for 16-bit raw data, `sc16` for 32-bit complex:
```yaml
inputs:
  in:
    num_ports: 1
    item_width: 16       # matches [15:0] TDATA
    nipc: 1
    info_fifo_depth: 32
    payload_fifo_depth: 32
    format: s16
```

### 3.3 — Output port
Set `item_width: 32` for sc16 complex output. Set `payload_fifo_depth` large enough to absorb one full output burst (e.g. one OFDM symbol = FFT + CP samples, rounded up to next power of 2):
```yaml
outputs:
  out:
    num_ports: 1
    item_width: 32       # matches [31:0] TDATA (sc16 = 16 real + 16 imag)
    nipc: 1
    info_fifo_depth: 32
    sideband_at_end: True
    payload_fifo_depth: 512   # must absorb one full output burst
    format: sc16
```

### 3.4 — Fix `make_var`
The auto-generated `make_var` contains an invalid hyphen. Change it to use the block name:
```yaml
fpga_includes:
  - include: "fpga/oot-blocks/rfnoc_block_<blockname>/Makefile.srcs"
    make_var: "$(RFNOC_BLOCK_<BLOCKNAME>_SRCS)"   # uppercase, underscores
```

**Format reference** (from UHD source):

| Format | item_width |
|--------|-----------|
| `sc16` | 32 |
| `sc8`  | 16 |
| `s16`  | 16 |
| `s8`   | 8 |
| `u8`   | 8 |
| `fc32` | 64 |
| `f32`  | 32 |

---

## Step 4 — Re-run rfnoc_modtool

```bash
rfnoc_modtool add <blockname>
```

This generates:
- `rfnoc/fpga/oot-blocks/rfnoc_block_<blockname>/rfnoc_block_<blockname>.sv` — **edit this**
- `rfnoc/fpga/oot-blocks/rfnoc_block_<blockname>/noc_shell_<blockname>.sv` — do not edit
- `rfnoc/fpga/oot-blocks/rfnoc_block_<blockname>/Makefile.srcs` — **edit this**
- `lib/<blockname>_block_control.cpp` — host-side controller
- `include/rfnoc/oot-blocks/<blockname>_block_control.hpp` — host-side header

---

## Step 5 — Copy HDL Coder Source Files

Copy all `.sv` files from the HDL Coder `ipcore/hdl/` directory into the block's FPGA directory:

```bash
cp <hdlcoder_project>/ipcore/<name>_v1_0/hdl/*.sv \
   rfnoc/fpga/oot-blocks/rfnoc_block_<blockname>/
```

> **Important:** Do NOT remove `ofdm_tx_dut.sv`, `ofdm_tx_axi4_stream_slave.sv`, or `ofdm_tx_axi4_stream_master.sv` — despite their names, these are synthesizable modules instantiated by the top-level IP, not testbench-only files.

---

## Step 6 — Write Makefile.srcs

Edit `rfnoc/fpga/oot-blocks/rfnoc_block_<blockname>/Makefile.srcs`:

```makefile
RFNOC_BLOCK_<BLOCKNAME>_SRCS := $(addprefix $(dir $(abspath $(lastword $(MAKEFILE_LIST)))), \
ofdm_tx_src_OFDM_Transmitter_pkg.sv \   # package file MUST be first
ofdm_tx_axi4_stream_slave.sv \
ofdm_tx_axi4_stream_master.sv \
ofdm_tx_dut.sv \
rfnoc_block_<blockname>.sv \
noc_shell_<blockname>.sv \
ofdm_tx.sv \
... all other .sv files (no testbenches) ...
)
```

**Rules:**
- Any SystemVerilog **package** file must come **first**
- Exclude `rfnoc_block_<blockname>_tb.sv` (testbench)
- Variable name must match `make_var` in the YAML

---

## Step 7 — Fix CMakeLists.txt for Mixed-Case Filenames

HDL Coder generates filenames with uppercase letters (e.g. `SimpleDualPortRAM_generic.sv`). The default `RFNOC_REGISTER_BLOCK_DIR()` macro uses a lowercase-only regex and will fail. Replace the macro in `rfnoc/fpga/oot-blocks/rfnoc_block_<blockname>/CMakeLists.txt`:

```cmake
# Use glob instead of RFNOC_REGISTER_BLOCK_DIR() to handle mixed-case filenames
file(GLOB _sv_files "${CMAKE_CURRENT_SOURCE_DIR}/*.sv")
install(FILES Makefile.srcs ${_sv_files}
    DESTINATION ${GATEWARE_PKG_DATA_DIR}/rfnoc_block_<blockname>
    COMPONENT gateware)
RFNOC_ADD_TB_DIR()
```

---

## Step 8 — Write the Block Wrapper

Edit `rfnoc/fpga/oot-blocks/rfnoc_block_<blockname>/rfnoc_block_<blockname>.sv`. Replace the placeholder user logic section:

```systemverilog
//---------------------------------------------------------------------------
// User Logic
//---------------------------------------------------------------------------

assign m_ctrlport_resp_ack  = 1'b0;
assign s_out_axis_tkeep     = 1'b1;

// Pass sideband signals through
assign s_out_axis_ttimestamp = m_in_axis_ttimestamp;
assign s_out_axis_thas_time  = m_in_axis_thas_time;
assign s_out_axis_tlength    = m_in_axis_tlength;
assign s_out_axis_teov       = m_in_axis_teov;
assign s_out_axis_teob       = m_in_axis_teob;

ofdm_tx ofdm_tx_i (
    .IPCORE_CLK                (axis_data_clk),   // ce clock
    .IPCORE_RESETN             (~axis_data_rst),
    .AXI4_Stream_Slave_TDATA   (m_in_axis_tdata),
    .AXI4_Stream_Slave_TVALID  (m_in_axis_tvalid),
    .AXI4_Stream_Slave_TREADY  (m_in_axis_tready),
    .AXI4_Stream_Master_TDATA  (s_out_axis_tdata),
    .AXI4_Stream_Master_TVALID (s_out_axis_tvalid),
    .AXI4_Stream_Master_TLAST  (s_out_axis_tlast),
    .AXI4_Stream_Master_TREADY (s_out_axis_tready)
);
```

> `axis_data_clk` is driven by `ce_clk` inside the NoC shell (because `clk_domain: ce` was set in the YAML).

---

## Step 9 — Fix Host-Side C++ Files

The auto-generated C++ files contain an invalid hyphen in the namespace. Fix both files:

**`include/rfnoc/oot-blocks/<blockname>_block_control.hpp`:**
```cpp
// Wrong:
namespace rfnoc { namespace oot-blocks {
class RFNOC_OOT-BLOCKS_API ...

// Correct:
namespace rfnoc::oot_blocks {
class RFNOC_OOT_BLOCKS_API ...
} // namespace rfnoc::oot_blocks
```

**`lib/<blockname>_block_control.cpp`:**
```cpp
// Wrong:
using namespace rfnoc::oot-blocks;

// Correct:
using namespace rfnoc::oot_blocks;
```

---

## Step 10 — Configure the Image Core

Edit or create an image core YAML in `icores/`. Add the block to `noc_blocks`, `connections`, and `clk_domains`:

```yaml
noc_blocks:
  ofdm_tx0:
    block_desc: 'ofdm_tx.yml'

connections:
  # TX: host sends payload → ofdm_tx → radio
  - { srcblk: ep0,      srcport: out0,  dstblk: ofdm_tx0, dstport: in_0  }
  - { srcblk: ofdm_tx0, srcport: out_0, dstblk: radio0,   dstport: in_0  }
  # RX: radio → host (direct, no DSP)
  - { srcblk: radio0,   srcport: out_0, dstblk: ep0,      dstport: in0   }

clk_domains:
  - { srcblk: _device_, srcport: ce, dstblk: ofdm_tx0, dstport: ce }
```

Register it as a CMake target in `icores/CMakeLists.txt`:
```cmake
RFNOC_REGISTER_IMAGE_CORE(SRC x440_CG_400_rfnoc_image_core_custom_ofdm.yml)
```

### Crossbar sizing

The `stream_endpoints` section determines how many ports the crossbar has. The crossbar grows quadratically with port count. With `chdr_width: 512` and 11 endpoints, timing closure becomes very difficult. **Only include endpoints you actually use.**

```yaml
stream_endpoints:
  ep0:          # used for your DSP block
    ctrl: True
    data: True
    buff_size_bytes: 524288
  ep4:          # used for a second radio channel (optional)
    ctrl: False
    data: True
    buff_size_bytes: 524288
```

The `crossbar_routes` matrix **must exactly match** the number of ports (network ports + stream endpoints). You cannot zero out rows for removed endpoints — you must remove the rows/columns entirely. With the example above (eth0, eth1, dma, ep0, ep4) the matrix is 5×5:

```yaml
crossbar_routes:
  #  eth0  eth1  dma   ep0   ep4
  - [ 1,   0,   0,   1,   1  ] # eth0
  - [ 0,   1,   0,   1,   1  ] # eth1
  - [ 0,   0,   1,   1,   1  ] # dma
  - [ 1,   1,   1,   0,   0  ] # ep0
  - [ 1,   1,   1,   0,   0  ] # ep4
```

### Unconnected radio ports

If you remove endpoints that were previously connected to radio channels, the image builder will refuse to run with:
```
⚠ Block port radio0.in_1 is not connected
⛔ Image configuration contains issues: Skipping build.
```

This is expected when intentionally using only some radio channels. The fix is to pass `--ignore-warnings` to `rfnoc_image_builder`. To make this permanent, edit the `RFNOC_REGISTER_IMAGE_CORE` macro in the top-level `CMakeLists.txt`:

```cmake
macro(RFNOC_REGISTER_IMAGE_CORE)
    ...
    add_custom_target(${_target_name}
        COMMAND ${_rfnoc_image_builder_exe} ... --ignore-warnings
    )
endmacro()
```

---

## Step 10b — Shared Package for Multiple Blocks

When two HDL Coder blocks are in the same image, both generate a `_pkg.sv` with identical type definitions (e.g. `vector_of_signed_logic_16`). Vivado sees both packages globally and reports:

```
[Synth 8-1045] 'vector_of_signed_logic_8' is visible via multiple package imports
```

**Fix:** Create a single shared package `ofdm_common_pkg.sv` that is the union of all typedefs from both blocks. Place it in the first block's directory and reference it from both `Makefile.srcs`.

**1. Create `rfnoc_block_<block1>/ofdm_common_pkg.sv`** — union of all typedefs from both `_pkg.sv` files:

```systemverilog
package ofdm_common_pkg;
  typedef logic [1:0]  vector_of_unsigned_logic_2;
  typedef logic [3:0]  vector_of_unsigned_logic_4;
  // ... all unique typedefs from both blocks ...
  typedef logic signed [31:0] vector_of_signed_logic_32;
endpackage: ofdm_common_pkg
```

**2. Replace the old package import in all source files** (run for each block):

```bash
find rfnoc/fpga/oot-blocks/rfnoc_block_<block>/ -name "*.sv" \
  -exec sed -i 's/import <block>_src_<Top>_pkg::\*/import ofdm_common_pkg::*/g' {} +
```

**3. In `rfnoc_block_<block1>/Makefile.srcs`** — put the shared package first:

```makefile
RFNOC_BLOCK_BLOCK1_SRCS := $(addprefix $(dir $(abspath $(lastword $(MAKEFILE_LIST)))), \
ofdm_common_pkg.sv \   # MUST be first
block1_axi4_stream_slave.sv \
...
)
```

**4. In `rfnoc_block_<block2>/Makefile.srcs`** — reference it via relative path:

```makefile
_OFDM_COMMON_PKG := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))../rfnoc_block_<block1>/ofdm_common_pkg.sv

RFNOC_BLOCK_BLOCK2_SRCS := $(_OFDM_COMMON_PKG) $(addprefix $(dir $(abspath $(lastword $(MAKEFILE_LIST)))), \
block2_axi4_stream_slave.sv \
...
)
```

### After regenerating HDL Coder files

If you regenerate the IP (e.g. to reduce filter taps), the typedef names in `_pkg.sv` may change (e.g. `vector_of_unsigned_logic_44` → `vector_of_unsigned_logic_43`). You must:

1. Copy the new `.sv` files from `ipcore/<name>_v1_0/hdl/` (preserving the RFNoC wrapper files)
2. Re-run the `sed` import replacement (all new files will have the original package name again)
3. Update `ofdm_common_pkg.sv` to reflect any typedef changes — diff the old and new `_pkg.sv` files to find what changed

---

## Step 11 — Build and Install the OOT Module

```bash
cd rfnoc-oot-blocks
mkdir -p build && cd build
cmake -DUHD_FPGA_DIR=/home/peter/git/uhd/fpga ../
make -j$(nproc)
sudo make install
```

---

## Step 12 — Build the Bitstream

```bash
cd rfnoc-oot-blocks/build
make x440_CG_400_rfnoc_image_core_custom_ofdm
```

The output bitstream will be in `build/` when timing is met, or in `build/build-<image_core_name>/x4xx.bit` when timing is violated (but the bitstream is still written and may work in practice for small violations).

---

## Timing Closure

### Reading the timing report

After a failed build, check `build/build-<name>/post_route_timing_summary.rpt`:

```
| Intra Clock Table
Clock       WNS(ns)   TNS Failing Endpoints
clk200      -0.165    401    ← platform crossbar
ce_clk      -0.073    167    ← your OFDM blocks
```

The `ce_clk` failures come from your HDL Coder logic. The `clk200` failures come from the RFNoC crossbar being too large.

### Common causes and fixes

| Symptom | Cause | Fix |
|---------|-------|-----|
| `clk200` failing, paths in `chdr_crossbar_nxn_i` | Too many stream endpoints → large crossbar | Remove unused endpoints from `stream_endpoints` and shrink `crossbar_routes` |
| `ce_clk` failing, paths in `u_subFilter/u_FilterTap_NNN` | Systolic FIR chain too long | Reduce filter taps to ≤128 in Simulink, regenerate HDL |
| `ce_clk` failing, paths in DSP → FF | Marginal routing, 1–20 endpoints | Retry with different `BUILD_SEED` |

### Retrying with a different seed

For marginal timing (WNS > −0.1ns, < 20 failing endpoints) a different placement seed often closes timing:

```bash
cd /home/peter/git/uhd/fpga/usrp3/top/x400
. ./setupenv.sh && make X440 BUILD_SEED=2 \
  BUILD_DIR=/path/to/build/build-<image_core_name> \
  IMAGE_CORE_NAME=usrp_x440_fpga_CG_400_custom_ofdm \
  RFNOC_OOT_MAKEFILE_SRCS=/usr/local/share/uhd/rfnoc/fpga/Makefile.srcs \
  BUILD_OUTPUT_DIR=/path/to/build \
  BUILD_IP_DIR=/path/to/build/build-ip
```

Try seeds 2, 3, 4, … until timing closes. **Do not delete the build folder** — `build-ip/` contains pre-compiled Xilinx IP (takes hours to regenerate) and is reused across all seeds.

### DSP filter tap limit

The xczu28dr has a maximum of **192 DSPs per column**. A systolic FIR filter with N taps uses N DSPs in a chain. If the chain exceeds the column boundary, Vivado reports:

```
[Place 30-876] DSP chain exceeds device column boundary
```

Even at exactly 192 taps the routing is very tight and timing often fails. Keep systolic filters to **≤128 taps** to leave routing margin.

To reduce taps in Simulink: shorten the coefficient vector (e.g. `corrWeights`) in the relevant subsystem (e.g. Cyclic Prefix Correlation) and regenerate HDL.

---

## Common Errors

| Error | Cause | Fix |
|-------|-------|-----|
| `unknown block description: ofdm_tx.yml` | Image builder can't find block descriptor | Add `-I /usr/local/share/uhd/rfnoc` or install first |
| `Permission denied` on UHD scripts | Scripts not executable | `sudo chmod +x /usr/share/uhd/.../tools/scripts/*.sh *.py` |
| `macro redefined AXI4S_ASSIGN` | Warning only, not an error | Ignore |
| `<pkg> is not declared` | Package file compiled after files that use it | Move package `.sv` file to top of `Makefile.srcs` |
| `module 'xxx' not found` | Source file not in `Makefile.srcs` | Add missing file |
| `_block.sv: No such file` during install | Mixed-case filenames break regex in `RFNOC_REGISTER_BLOCK_DIR()` | Use `file(GLOB ...)` in `CMakeLists.txt` |
| `namespace oot-blocks` C++ error | Auto-generated code uses hyphen in namespace | Replace with `oot_blocks` in `.hpp` and `.cpp` |
| `X visible via multiple package imports` | Two HDL Coder blocks define identical types | Create shared `ofdm_common_pkg.sv`, replace all imports via `sed` |
| `DSP chain exceeds device column boundary` | Systolic FIR filter has >192 taps | Reduce to ≤128 taps in Simulink and regenerate |
| `Block port radio0.in_N is not connected` | Removed endpoints leave radio ports unconnected | Add `--ignore-warnings` to `rfnoc_image_builder` call |
| Timing not met after copying new HDL files | Regenerated files still use old package name | Re-run `sed` to replace package imports; update `ofdm_common_pkg.sv` if typedefs changed |
