//
// Copyright 2026 <author>
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Module: rfnoc_block_ofdm_rx_sl
//
// Description:
//
//   OFDM receiver RFNoC block. This is the exact counterpart of ofdm_tx_sl: it
//   consumes a stream of sc16 I/Q samples (the captured OFDM waveform, item32
//   layout {I[31:16], Q[15:0]}) on its 'in' port and produces the recovered
//   payload on its 'out' port. The 4096-point core emits one EQUALIZED QPSK
//   SYMBOL (sc16 I/Q) per data resource element (29700 per OFDM frame);
//   symbol-to-bit demapping happens on the host.
//
//   The OFDM_Receiver core performs synchronization (timing + optional frequency
//   correction), OFDM demodulation (CP removal + FFT), channel estimation /
//   equalization, and QPSK demodulation. It is driven by two control inputs,
//   'start' and 'freqCorrectionEn', exposed as ctrlport registers. peakInfo
//   (correlation / threshold / timing offset / frequency offset) is latched into
//   debug read registers when the core asserts peakInfoValid.
//
// Parameters:
//
//   THIS_PORTID : Control crossbar port to which this block is connected
//   CHDR_W      : AXIS-CHDR data bus width
//   MTU         : Maximum transmission unit (i.e., maximum packet size in
//                 CHDR words is 2**MTU).
//

`default_nettype none

module rfnoc_block_ofdm_rx_sl #(
  parameter [9:0] THIS_PORTID     = 10'd0,
  parameter       CHDR_W          = 128,
  parameter [5:0] MTU             = 10
)(
  // RFNoC Framework Clocks and Resets
  input  wire                   rfnoc_chdr_clk,
  input  wire                   rfnoc_ctrl_clk,
  input  wire                   ce_clk,
  // 250 MHz data-path clock generated inside this block (MMCM, from ce_clk).
  // Declared 'direction: out' in the block YAML, so the image core treats this
  // as a block output and the block drives it.
  output wire                   ce_250_clk,
  // AXIS-CHDR Input Ports (from framework)
  input  wire [(1)*CHDR_W-1:0] s_rfnoc_chdr_tdata,
  input  wire [(1)-1:0]        s_rfnoc_chdr_tlast,
  input  wire [(1)-1:0]        s_rfnoc_chdr_tvalid,
  output wire [(1)-1:0]        s_rfnoc_chdr_tready,
  // AXIS-CHDR Output Ports (to framework)
  output wire [(1)*CHDR_W-1:0] m_rfnoc_chdr_tdata,
  output wire [(1)-1:0]        m_rfnoc_chdr_tlast,
  output wire [(1)-1:0]        m_rfnoc_chdr_tvalid,
  input  wire [(1)-1:0]        m_rfnoc_chdr_tready,
  // AXIS-Ctrl Input Port (from framework)
  input  wire [31:0]            s_rfnoc_ctrl_tdata,
  input  wire                   s_rfnoc_ctrl_tlast,
  input  wire                   s_rfnoc_ctrl_tvalid,
  output wire                   s_rfnoc_ctrl_tready,
  // AXIS-Ctrl Output Port (to framework)
  output wire [31:0]            m_rfnoc_ctrl_tdata,
  output wire                   m_rfnoc_ctrl_tlast,
  output wire                   m_rfnoc_ctrl_tvalid,
  input  wire                   m_rfnoc_ctrl_tready,
  // RFNoC Backend Interface
  input  wire [511:0]           rfnoc_core_config,
  output wire [511:0]           rfnoc_core_status
);

  //---------------------------------------------------------------------------
  // Signal Declarations
  //---------------------------------------------------------------------------

  // Clocks and Resets
  wire               ctrlport_clk;
  wire               ctrlport_rst;
  wire               axis_data_clk;
  wire               axis_data_rst;
  wire               ce_250_rst;    // ce_250_clk-domain reset from the NoC shell
  wire               ce_250_locked; // MMCM lock status for the 250 MHz clock
  // CtrlPort Master
  wire               m_ctrlport_req_wr;
  wire               m_ctrlport_req_rd;
  wire [19:0]        m_ctrlport_req_addr;
  wire [31:0]        m_ctrlport_req_data;
  reg                m_ctrlport_resp_ack;
  reg  [31:0]        m_ctrlport_resp_data;
  // Data Stream to User Logic: in (captured OFDM waveform, sc16 item32)
  wire [32*4-1:0]    m_in_axis_tdata;
  wire [4-1:0]       m_in_axis_tkeep;
  wire               m_in_axis_tlast;
  wire               m_in_axis_tvalid;
  wire               m_in_axis_tready;
  wire [63:0]        m_in_axis_ttimestamp;
  wire               m_in_axis_thas_time;
  wire [15:0]        m_in_axis_tlength;
  wire               m_in_axis_teov;
  wire               m_in_axis_teob;
  // Data Stream from User Logic: out (packed payload dibits)
  wire [32*4-1:0]    s_out_axis_tdata;
  wire [3:0]         s_out_axis_tkeep;
  wire               s_out_axis_tlast;
  wire               s_out_axis_tvalid;
  wire               s_out_axis_tready;
  wire [63:0]        s_out_axis_ttimestamp;
  wire               s_out_axis_thas_time;
  wire [15:0]        s_out_axis_tlength;
  wire               s_out_axis_teov;
  wire               s_out_axis_teob;

  //---------------------------------------------------------------------------
  // 250 MHz Data-Path Clock Generation for X4_400 (burst-mode operation)
  //---------------------------------------------------------------------------
  //
  // X4_400 delivers up to 491.52 MSps. The Simulink receiver core consumes one
  // sample per clk_enable, so at 491.52 MSps the radio outpaces the core and
  // the block operates in BURST mode: the deep NoC-shell payload FIFO (see
  // ofdm_rx_sl.yml, payload_fifo_depth) absorbs the rate deficit for up to ~4
  // back-to-back OFDM frames per burst, and the backlog drains during idle
  // time between bursts (sustainable duty cycle = 250/491.52 = 50.9%).
  //
  // 250 MHz is the empirically proven ceiling for this core, NOT a lazy
  // default: the last full-image build closed 250 MHz with only 0.054 ns
  // slack, and an out-of-context synthesis of the regenerated core (HDL Coder
  // TargetFrequency 368.64) still showed WNS = -1.02 ns at a 2.712 ns
  // constraint, i.e. Fmax ~= 265 MHz, limited by the unpipelined
  // magnitude-square multiply in Channel_Equalization. Do not raise this clock
  // until that path is pipelined in the Simulink model and the correlator
  // FIR's >192-DSP cascade chain is broken up (it currently fails placement
  // outright). Continuous 491.52 MSps operation would additionally require a
  // 2-samples-per-clock (SSR-2) regeneration of the core.
  //
  //   VCO    = 266.667 MHz * 3.750        = 1000.0 MHz   (in 800-1500 range)
  //   ce_250 = VCO / 4.0                  = 250.0 MHz    (name kept for shell ABI)
  //---------------------------------------------------------------------------

  wire ce_250_clk_unbuf;
  wire ce_250_fb_unbuf;
  wire ce_250_fb;

  MMCME4_ADV #(
    .BANDWIDTH          ("OPTIMIZED"),
    .CLKOUT4_CASCADE    ("FALSE"),
    .COMPENSATION       ("AUTO"),
    .STARTUP_WAIT       ("FALSE"),
    .DIVCLK_DIVIDE      (1),
    .CLKFBOUT_MULT_F    (3.750),
    .CLKFBOUT_PHASE     (0.000),
    .CLKFBOUT_USE_FINE_PS ("FALSE"),
    .CLKOUT0_DIVIDE_F   (4.000),
    .CLKOUT0_PHASE      (0.000),
    .CLKOUT0_DUTY_CYCLE (0.500),
    .CLKOUT0_USE_FINE_PS ("FALSE"),
    .CLKIN1_PERIOD      (3.750)
  ) ce_250_mmcm_i (
    .CLKFBOUT     (ce_250_fb_unbuf),
    .CLKFBOUTB    (),
    .CLKOUT0      (ce_250_clk_unbuf),
    .CLKOUT0B     (),
    .CLKOUT1      (), .CLKOUT1B (),
    .CLKOUT2      (), .CLKOUT2B (),
    .CLKOUT3      (), .CLKOUT3B (),
    .CLKOUT4      (),
    .CLKOUT5      (),
    .CLKOUT6      (),
    .CLKFBIN      (ce_250_fb),
    .CLKIN1       (ce_clk),
    .CLKIN2       (1'b0),
    .CLKINSEL     (1'b1),
    .DADDR        (7'h0),
    .DCLK         (1'b0),
    .DEN          (1'b0),
    .DI           (16'h0),
    .DO           (),
    .DRDY         (),
    .DWE          (1'b0),
    .CDDCDONE     (),
    .CDDCREQ      (1'b0),
    .PSCLK        (1'b0),
    .PSEN         (1'b0),
    .PSINCDEC     (1'b0),
    .PSDONE       (),
    .LOCKED       (ce_250_locked),
    .CLKINSTOPPED (),
    .CLKFBSTOPPED (),
    .PWRDWN       (1'b0),
    .RST          (1'b0)
  );

  BUFG ce_250_fb_bufg_i (
    .I (ce_250_fb_unbuf),
    .O (ce_250_fb)
  );

  BUFG ce_250_bufg_i (
    .I (ce_250_clk_unbuf),
    .O (ce_250_clk)
  );

  //---------------------------------------------------------------------------
  // NoC Shell
  //---------------------------------------------------------------------------

  noc_shell_ofdm_rx_sl #(
    .CHDR_W              (CHDR_W),
    .THIS_PORTID         (THIS_PORTID),
    .MTU                 (MTU)
  ) noc_shell_ofdm_rx_sl_i (
    //---------------------
    // Framework Interface
    //---------------------

    // Clock Inputs
    .rfnoc_chdr_clk      (rfnoc_chdr_clk),
    .rfnoc_ctrl_clk      (rfnoc_ctrl_clk),
    .ce_clk              (ce_clk),
    .ce_250_clk          (ce_250_clk),
    // Reset Outputs
    .rfnoc_chdr_rst      (),
    .rfnoc_ctrl_rst      (),
    .ce_rst              (),
    .ce_250_rst          (ce_250_rst),
    // CHDR Input Ports  (from framework)
    .s_rfnoc_chdr_tdata  (s_rfnoc_chdr_tdata),
    .s_rfnoc_chdr_tlast  (s_rfnoc_chdr_tlast),
    .s_rfnoc_chdr_tvalid (s_rfnoc_chdr_tvalid),
    .s_rfnoc_chdr_tready (s_rfnoc_chdr_tready),
    // CHDR Output Ports (to framework)
    .m_rfnoc_chdr_tdata  (m_rfnoc_chdr_tdata),
    .m_rfnoc_chdr_tlast  (m_rfnoc_chdr_tlast),
    .m_rfnoc_chdr_tvalid (m_rfnoc_chdr_tvalid),
    .m_rfnoc_chdr_tready (m_rfnoc_chdr_tready),
    // AXIS-Ctrl Input Port (from framework)
    .s_rfnoc_ctrl_tdata  (s_rfnoc_ctrl_tdata),
    .s_rfnoc_ctrl_tlast  (s_rfnoc_ctrl_tlast),
    .s_rfnoc_ctrl_tvalid (s_rfnoc_ctrl_tvalid),
    .s_rfnoc_ctrl_tready (s_rfnoc_ctrl_tready),
    // AXIS-Ctrl Output Port (to framework)
    .m_rfnoc_ctrl_tdata  (m_rfnoc_ctrl_tdata),
    .m_rfnoc_ctrl_tlast  (m_rfnoc_ctrl_tlast),
    .m_rfnoc_ctrl_tvalid (m_rfnoc_ctrl_tvalid),
    .m_rfnoc_ctrl_tready (m_rfnoc_ctrl_tready),

    //---------------------
    // Client Interface
    //---------------------

    // CtrlPort Clock and Reset
    .ctrlport_clk              (ctrlport_clk),
    .ctrlport_rst              (ctrlport_rst),
    // CtrlPort Master
    .m_ctrlport_req_wr         (m_ctrlport_req_wr),
    .m_ctrlport_req_rd         (m_ctrlport_req_rd),
    .m_ctrlport_req_addr       (m_ctrlport_req_addr),
    .m_ctrlport_req_data       (m_ctrlport_req_data),
    .m_ctrlport_resp_ack       (m_ctrlport_resp_ack),
    .m_ctrlport_resp_data      (m_ctrlport_resp_data),

    // AXI-Stream Clock and Reset
    .axis_data_clk (axis_data_clk),
    .axis_data_rst (axis_data_rst),
    // Data Stream to User Logic: in
    .m_in_axis_tdata      (m_in_axis_tdata),
    .m_in_axis_tkeep      (m_in_axis_tkeep),
    .m_in_axis_tlast      (m_in_axis_tlast),
    .m_in_axis_tvalid     (m_in_axis_tvalid),
    .m_in_axis_tready     (m_in_axis_tready),
    .m_in_axis_ttimestamp (m_in_axis_ttimestamp),
    .m_in_axis_thas_time  (m_in_axis_thas_time),
    .m_in_axis_tlength    (m_in_axis_tlength),
    .m_in_axis_teov       (m_in_axis_teov),
    .m_in_axis_teob       (m_in_axis_teob),
    // Data Stream from User Logic: out
    .s_out_axis_tdata      (s_out_axis_tdata),
    .s_out_axis_tkeep      (s_out_axis_tkeep),
    .s_out_axis_tlast      (s_out_axis_tlast),
    .s_out_axis_tvalid     (s_out_axis_tvalid),
    .s_out_axis_tready     (s_out_axis_tready),
    .s_out_axis_ttimestamp (s_out_axis_ttimestamp),
    .s_out_axis_thas_time  (s_out_axis_thas_time),
    .s_out_axis_tlength    (s_out_axis_tlength),
    .s_out_axis_teov       (s_out_axis_teov),
    .s_out_axis_teob       (s_out_axis_teob),

    //---------------------------
    // RFNoC Backend Interface
    //---------------------------
    .rfnoc_core_config   (rfnoc_core_config),
    .rfnoc_core_status   (rfnoc_core_status)
  );

  //---------------------------------------------------------------------------
  // User Logic
  //---------------------------------------------------------------------------

  // Data-path reset for the 250 MHz (ce_250) domain. Combine the NoC-shell
  // ce_250 reset with the MMCM lock status so the OFDM core and its axis-domain
  // logic stay in reset until the 250 MHz clock is stable. Mirrors ofdm_tx_sl.
  wire axis_data_rst_locked = axis_data_rst | ~ce_250_locked;

  //---------------------------------------------------------------------------
  // Control / status registers (ctrlport_clk = rfnoc_chdr domain)
  //---------------------------------------------------------------------------
  //
  //   REG_START            (w/r) : OFDM_Receiver 'start' input (level). Raise to
  //                                arm synchronization. Default 1 (auto-run).
  //   REG_FREQ_CORR_EN     (w/r) : OFDM_Receiver 'freqCorrectionEn' input.
  //                                Default 1 (frequency correction on).
  //   REG_PEAK_CORRELATION (r)   : latched peakInfo_correlation (ufix32_En24)
  //   REG_PEAK_THRESHOLD   (r)   : latched peakInfo_threshold   (ufix32_En24)
  //   REG_PEAK_TOFFSET     (r)   : latched peakInfo_tOffset      (ufix12, decimated-domain)
  //   REG_PEAK_FOFFSET     (r)   : latched peakInfo_fOffset      (int32)
  //   REG_PEAK_COUNT       (r)   : number of peakInfoValid strobes seen (debug)
  //
  //---------------------------------------------------------------------------

  localparam REG_START_ADDR            = 20'h00;
  localparam REG_FREQ_CORR_EN_ADDR     = 20'h04;
  localparam REG_PEAK_CORRELATION_ADDR = 20'h08;
  localparam REG_PEAK_THRESHOLD_ADDR   = 20'h0C;
  localparam REG_PEAK_TOFFSET_ADDR     = 20'h10;
  localparam REG_PEAK_FOFFSET_ADDR     = 20'h14;
  localparam REG_PEAK_COUNT_ADDR       = 20'h18;
  localparam REG_PL_OVERFLOW_ADDR      = 20'h1C;  // (r) sticky: payload FIFO overflowed

  reg        reg_start         = 1'b1;  // default: receiver armed
  reg        reg_freq_corr_en  = 1'b1;  // default: frequency correction on

  wire        start_axis;
  wire        freq_corr_en_axis;

  synchronizer #(.WIDTH(1), .STAGES(2), .INITIAL_VAL(1'b1), .FALSE_PATH_TO_IN(1)
  ) start_sync_i (
    .clk (axis_data_clk), .rst (axis_data_rst_locked),
    .in  (reg_start), .out (start_axis)
  );

  synchronizer #(.WIDTH(1), .STAGES(2), .INITIAL_VAL(1'b1), .FALSE_PATH_TO_IN(1)
  ) freq_corr_sync_i (
    .clk (axis_data_clk), .rst (axis_data_rst_locked),
    .in  (reg_freq_corr_en), .out (freq_corr_en_axis)
  );

  // Treat start=0 as a data-path re-arm, not just "do not search". The OFDM
  // receiver is stateful; holding its reset while disarmed makes every
  // start False->True transition a clean synchronizer acquisition.
  wire rx_core_rst = axis_data_rst_locked | ~start_axis;

  // peakInfo debug values, captured in the axis domain and brought across to the
  // ctrlport domain with a toggle handshake (data is stable when the toggle edge
  // arrives, so the multi-bit buses can be sampled directly).
  wire [31:0] peakInfo_correlation;
  wire [31:0] peakInfo_threshold;
  wire [11:0] peakInfo_tOffset;
  wire [31:0] peakInfo_fOffset;
  wire        peakInfoValid;

  reg  [31:0] peak_corr_axis, peak_thr_axis, peak_foff_axis;
  reg  [11:0] peak_toff_axis;
  reg  [31:0] peak_count_axis;
  reg         peak_toggle_axis = 1'b0;

  always @(posedge axis_data_clk) begin
    if (rx_core_rst) begin
      peak_corr_axis   <= '0;
      peak_thr_axis    <= '0;
      peak_foff_axis   <= '0;
      peak_toff_axis   <= '0;
      peak_count_axis  <= '0;
      peak_toggle_axis <= 1'b0;
    end else if (peakInfoValid) begin
      peak_corr_axis   <= peakInfo_correlation;
      peak_thr_axis    <= peakInfo_threshold;
      peak_foff_axis   <= peakInfo_fOffset;
      peak_toff_axis   <= peakInfo_tOffset;
      peak_count_axis  <= peak_count_axis + 1'b1;
      peak_toggle_axis <= ~peak_toggle_axis;
    end
  end

  wire peak_toggle_cp;
  synchronizer #(.WIDTH(1), .STAGES(2), .INITIAL_VAL(1'b0), .FALSE_PATH_TO_IN(1)
  ) peak_toggle_sync_i (
    .clk (ctrlport_clk), .rst (ctrlport_rst),
    .in  (peak_toggle_axis), .out (peak_toggle_cp)
  );

  reg         peak_toggle_cp_d = 1'b0;
  reg  [31:0] peak_corr_cp, peak_thr_cp, peak_foff_cp, peak_count_cp;
  reg  [11:0] peak_toff_cp;

  always @(posedge ctrlport_clk) begin
    if (ctrlport_rst) begin
      peak_toggle_cp_d <= 1'b0;
      peak_corr_cp     <= '0;
      peak_thr_cp      <= '0;
      peak_foff_cp     <= '0;
      peak_toff_cp     <= '0;
      peak_count_cp    <= '0;
    end else begin
      peak_toggle_cp_d <= peak_toggle_cp;
      if (peak_toggle_cp ^ peak_toggle_cp_d) begin
        peak_corr_cp  <= peak_corr_axis;
        peak_thr_cp   <= peak_thr_axis;
        peak_foff_cp  <= peak_foff_axis;
        peak_toff_cp  <= peak_toff_axis;
        peak_count_cp <= peak_count_axis;
      end
    end
  end

  always @(posedge ctrlport_clk) begin
    if (ctrlport_rst) begin
      m_ctrlport_resp_ack <= 1'b0;
      reg_start           <= 1'b1;
      reg_freq_corr_en    <= 1'b1;
    end else begin
      m_ctrlport_resp_ack <= 1'b0;

      if (m_ctrlport_req_rd) begin
        m_ctrlport_resp_ack <= 1'b1;
        case (m_ctrlport_req_addr)
          REG_START_ADDR:            m_ctrlport_resp_data <= {31'b0, reg_start};
          REG_FREQ_CORR_EN_ADDR:     m_ctrlport_resp_data <= {31'b0, reg_freq_corr_en};
          REG_PEAK_CORRELATION_ADDR: m_ctrlport_resp_data <= peak_corr_cp;
          REG_PEAK_THRESHOLD_ADDR:   m_ctrlport_resp_data <= peak_thr_cp;
          REG_PEAK_TOFFSET_ADDR:     m_ctrlport_resp_data <= {20'b0, peak_toff_cp};
          REG_PEAK_FOFFSET_ADDR:     m_ctrlport_resp_data <= peak_foff_cp;
          REG_PEAK_COUNT_ADDR:       m_ctrlport_resp_data <= peak_count_cp;
          REG_PL_OVERFLOW_ADDR:      m_ctrlport_resp_data <= {31'b0, pl_overflow_cp};
          default:                   m_ctrlport_resp_data <= 32'b0;
        endcase
      end

      if (m_ctrlport_req_wr) begin
        m_ctrlport_resp_ack <= 1'b1;
        case (m_ctrlport_req_addr)
          REG_START_ADDR:        reg_start        <= m_ctrlport_req_data[0];
          REG_FREQ_CORR_EN_ADDR: reg_freq_corr_en <= m_ctrlport_req_data[0];
        endcase
      end
    end
  end

  //---------------------------------------------------------------------------
  // OFDM Receiver
  //---------------------------------------------------------------------------
  //
  // The captured waveform arrives on the 'in' port as sc16 item32 words
  // ({I[31:16], Q[15:0]}, Q1.15). Drive the core one input sample per enabled
  // cycle: clk_enable gates on input validity, and rxValid is then always
  // asserted on an advanced cycle. tready is held high -- the free-running core
  // must not be back-pressured or synchronization breaks, so we never stall the
  // gearbox output. At 491.52 MSps the radio outpaces the 250 MHz core; the
  // deep NoC-shell payload FIFO upstream of the gearbox absorbs the burst
  // backlog (see the clocking comment above), and underflow gaps between bursts
  // simply freeze the pipeline. Mirrors ofdm_tx_sl's clk_enable gating.
  //---------------------------------------------------------------------------

  //---------------------------------------------------------------------------
  // Burst-absorption FIFO: 2 x 16384 payload words (128-bit) in cascade =
  // 131072 samples total, the same budget as before, but structured so each
  // stage's BRAM read mux is half the size and the stage boundary adds a
  // pipeline register -- a single 32768-deep axi_fifo failed 250 MHz timing
  // in the txrx image (its ~120-RAMB36 read path was the critical path).
  // At 491.52 MSps input vs the 250 MHz core, this FIFO absorbs the rate
  // deficit for ~4 back-to-back 61264-sample frames per capture.
  //---------------------------------------------------------------------------
  wire [132:0] buf_stage_tdata;
  wire         buf_stage_tvalid, buf_stage_tready;
  wire [132:0] buf_out_tdata;
  wire         buf_out_tvalid, buf_out_tready;

  axi_fifo #(
    .WIDTH (133),
    .SIZE  (14)
  ) burst_fifo_a_i (
    .clk      (axis_data_clk),
    .reset    (rx_core_rst),
    .clear    (1'b0),
    .i_tdata  ({m_in_axis_tkeep, m_in_axis_tlast, m_in_axis_tdata}),
    .i_tvalid (m_in_axis_tvalid),
    .i_tready (m_in_axis_tready),
    .o_tdata  (buf_stage_tdata),
    .o_tvalid (buf_stage_tvalid),
    .o_tready (buf_stage_tready),
    .space    (),
    .occupied ()
  );

  axi_fifo #(
    .WIDTH (133),
    .SIZE  (14)
  ) burst_fifo_b_i (
    .clk      (axis_data_clk),
    .reset    (rx_core_rst),
    .clear    (1'b0),
    .i_tdata  (buf_stage_tdata),
    .i_tvalid (buf_stage_tvalid),
    .i_tready (buf_stage_tready),
    .o_tdata  (buf_out_tdata),
    .o_tvalid (buf_out_tvalid),
    .o_tready (buf_out_tready),
    .space    (),
    .occupied ()
  );

  // SSR-2: the core eats a PAIR of samples per enabled tick (2 x 250 MHz =
  // 500 MS/s >= 491.52 MS/s), so one 128-bit beat (4 samples) becomes TWO
  // ticks. The burst FIFO is no longer a rate-budget requirement (drain now
  // exceeds the radio rate) -- it just smooths packet jitter, and CONTINUOUS
  // stream commands are legal.
  wire [31:0] rx_pair0_tdata;   // lane 0 = earlier/even sample
  wire [31:0] rx_pair1_tdata;   // lane 1 = later/odd sample
  wire        rx_pair_tvalid;
  wire        rx_pair_tready;

  axis_nipc4_to_pairs_rx rx_nipc4_to_pairs_i (
    .clk      (axis_data_clk),
    .rst      (rx_core_rst),
    .s_tdata  (buf_out_tdata[127:0]),
    .s_tkeep  (buf_out_tdata[132:129]),
    .s_tvalid (buf_out_tvalid),
    .s_tready (buf_out_tready),
    .m_tdata0 (rx_pair0_tdata),
    .m_tdata1 (rx_pair1_tdata),
    .m_tvalid (rx_pair_tvalid),
    .m_tready (rx_pair_tready)
  );

  wire core_enb = rx_pair_tvalid;     // advance only when an input PAIR is present
  assign rx_pair_tready = 1'b1;       // always accept (core can't be stalled)

  //---------------------------------------------------------------------------
  // Front-end warm-up gate on 'start'
  //---------------------------------------------------------------------------
  // The detection test is |corr|^2 > max(corrThreshold*energy, hardThreshold).
  // Right after reset the 256-tap sync correlator and the Nfft-sample energy
  // moving-average are still full of zeros, so 'energy' ~ 0 and the threshold
  // drops to its hardThreshold floor; meanwhile the partially-filled correlator
  // emits a fixed-point startup transient that clears that floor and latches a
  // FALSE lock on the very first sample (observed as tOffset=1 on both a
  // noise-embedded waveform and on pure noise). Once the windows are full the
  // matched filter rejects noise on its own.
  //
  // Fix: hold the core's 'start' low until WARMUP_SAMPS *valid* samples (not
  // clock cycles -- count core_enb so pipeline freezes don't warm up early)
  // have flowed, i.e. until the front-end windows are full and the threshold is
  // energy-driven. The 4096-point core's sync front end is DECIMATED by 16:
  // its fill depth is the 384-tap decimation filter plus the 280-tap
  // decimated correlator (280*16 = 4480 full-rate samples) =~ 4900 samples,
  // so WARMUP_SAMPS = 5120. Host captures must provide AT LEAST that much
  // quiet lead-in before the first preamble (set the test scripts'
  // GUARD_SAMPS >= 6144).
  // SSR-2: one enabled tick = one PAIR, so 5120 samples = 2560 ticks.
  localparam int WARMUP_TICKS = 5120/2;
  reg [$clog2(WARMUP_TICKS+1)-1:0] warmup_cnt = '0;
  reg                              warmed_up   = 1'b0;
  always @(posedge axis_data_clk) begin
    if (rx_core_rst) begin
      warmup_cnt <= '0;
      warmed_up  <= 1'b0;
    end else if (core_enb && !warmed_up) begin
      if (warmup_cnt == WARMUP_TICKS-1) warmed_up <= 1'b1;
      else                              warmup_cnt <= warmup_cnt + 1'b1;
    end
  end
  wire start_gated = start_axis & warmed_up;   // host 'start', gated by warm-up

  wire [15:0] rxPayload_re;
  wire [15:0] rxPayload_im;
  wire        rxPayloadValid;

  // SSR-2 lane arrays (lane 0 = earlier sample of the pair)
  wire signed [15:0] core_rxData_re [0:1];
  wire signed [15:0] core_rxData_im [0:1];
  assign core_rxData_re[0] = rx_pair0_tdata[31:16];
  assign core_rxData_im[0] = rx_pair0_tdata[15:0];
  assign core_rxData_re[1] = rx_pair1_tdata[31:16];
  assign core_rxData_im[1] = rx_pair1_tdata[15:0];

  OFDM_Receiver ofdm_receiver_i (
    .clk                  (axis_data_clk),
    .reset                (rx_core_rst),
    .clk_enable           (core_enb),
    .rxData_re            (core_rxData_re),
    .rxData_im            (core_rxData_im),
    .rxValid              (1'b1),
    .start                (start_gated),
    .freqCorrectionEn     (freq_corr_en_axis),
    .ce_out               (),
    .rxPayload_re         (rxPayload_re),
    .rxPayload_im         (rxPayload_im),
    .rxPayloadValid       (rxPayloadValid),
    .peakInfo_correlation (peakInfo_correlation),
    .peakInfo_threshold   (peakInfo_threshold),
    .peakInfo_tOffset     (peakInfo_tOffset),
    .peakInfo_fOffset     (peakInfo_fOffset),
    .peakInfoValid        (peakInfoValid)
  );

  //---------------------------------------------------------------------------
  // Payload packing
  //---------------------------------------------------------------------------
  //
  // The 4096-point core outputs one EQUALIZED QPSK SYMBOL (int16 I/Q) per
  // rxPayloadValid -- pack it directly as an sc16 item32 word {I[31:16],
  // Q[15:0]}. The word is valid on (rxPayloadValid & core_enb) -- gate with
  // core_enb so a symbol held across a pipeline freeze is not counted twice.
  // (The old small-geometry core emitted hard dibits and needed
  // axis_dibit_pack; symbol demapping now happens on the host.)
  //---------------------------------------------------------------------------

  // The downstream (4-word gearbox -> shell packetizer) BACKPRESSURES: the
  // gearbox stalls its input on every 4th word whenever the shell inserts a
  // CHDR header. The core itself cannot be stalled, so buffer the payload in
  // a FIFO deep enough to ride out those stalls (payload bursts at <= 1
  // word/cycle for 3300 of every 4376 cycles; the drain sustains ~1
  // word/cycle minus a few header cycles per 1650-word packet, so a
  // 512-deep FIFO is generous). If it ever overflows, latch the sticky
  // REG_PL_OVERFLOW diagnostic -- symbols would be silently lost.
  wire [31:0] rx_payload_word_tdata;
  wire        rx_payload_word_tvalid;
  wire        rx_payload_word_tready;
  wire        rx_payload_word_tlast;
  wire        pl_fifo_i_tready;
  wire        pl_word_push = rxPayloadValid & core_enb;

  axi_fifo #(
    .WIDTH (32),
    .SIZE  (9)
  ) payload_fifo_i (
    .clk      (axis_data_clk),
    .reset    (rx_core_rst),
    .clear    (1'b0),
    .i_tdata  ({rxPayload_re, rxPayload_im}),
    .i_tvalid (pl_word_push),
    .i_tready (pl_fifo_i_tready),
    .o_tdata  (rx_payload_word_tdata),
    .o_tvalid (rx_payload_word_tvalid),
    .o_tready (rx_payload_word_tready),
    .space    (),
    .occupied ()
  );

  reg pl_overflow_axis = 1'b0;
  always @(posedge axis_data_clk) begin
    if (rx_core_rst)
      pl_overflow_axis <= 1'b0;
    else if (pl_word_push && !pl_fifo_i_tready)
      pl_overflow_axis <= 1'b1;
  end

  // Quasi-static sticky flag: a plain 2-FF synchronizer into ctrlport.
  wire pl_overflow_cp;
  synchronizer #(.WIDTH(1), .STAGES(2), .INITIAL_VAL(1'b0), .FALSE_PATH_TO_IN(1)
  ) pl_overflow_sync_i (
    .clk (ctrlport_clk), .rst (ctrlport_rst),
    .in  (pl_overflow_axis), .out (pl_overflow_cp)
  );

  //---------------------------------------------------------------------------
  // Output packetization
  //---------------------------------------------------------------------------
  //
  // axis_data_to_chdr (SIDEBAND_AT_END) frames a CHDR packet on each s_axis
  // tlast. One OFDM frame is now 29700 equalized symbols (9 data symbols x
  // 3300 subcarriers) = 118800 bytes -- far beyond one CHDR packet -- so chunk
  // the stream every WORDS_PER_PKT words: 1650 words = 6600 bytes per packet,
  // exactly 18 packets per OFDM frame.
  //---------------------------------------------------------------------------

  localparam int WORDS_PER_PKT = 1650;    // 29700 / 18, fits jumbo-frame MTU

  // One frame is 29700 dibits = 1856.25 payload words -- NOT an integer, and
  // captures are bursts, so the payload stream rarely ends on a WORDS_PER_PKT
  // boundary. The shell (SIDEBAND_AT_END) only ships a packet on tlast, so
  // without help the tail of every capture would be STRANDED as a partial
  // packet (observed: the last ~619 words of a 3-frame burst never reached
  // the host). Fix: a one-word skid stage so tlast can be decided by looking
  // at whether MORE payload follows -- the held word is emitted with tlast
  // when the packet is full OR when the payload has gone idle for
  // FLUSH_IDLE_CYCLES (end of burst). A premature flush merely yields a
  // short packet, which is harmless.
  localparam int FLUSH_IDLE_CYCLES = 4096;   // ~16 us at 250 MHz

  reg  [31:0] pl_hold_data = '0;
  reg         pl_hold_v    = 1'b0;
  reg  [$clog2(FLUSH_IDLE_CYCLES)-1:0] pl_idle_cnt = '0;
  wire        pl_idle_timeout = (pl_idle_cnt == FLUSH_IDLE_CYCLES-1);

  reg [$clog2(WORDS_PER_PKT)-1:0] out_word_cnt = '0;
  wire at_pkt_end = (out_word_cnt == WORDS_PER_PKT-1);

  // Emit the held word once we know how to set tlast: another word is ready
  // (not last unless the packet is full), the packet is full (last), or the
  // idle flush fires (last).
  wire        gear_tready;
  wire        gear_emit   = pl_hold_v &&
                            (rx_payload_word_tvalid || at_pkt_end || pl_idle_timeout);
  wire        gear_tlast  = at_pkt_end || (pl_idle_timeout && !rx_payload_word_tvalid);
  assign rx_payload_word_tready = !pl_hold_v || (gear_emit && gear_tready);

  always @(posedge axis_data_clk) begin
    if (rx_core_rst) begin
      pl_hold_v   <= 1'b0;
      pl_idle_cnt <= '0;
      out_word_cnt <= '0;
    end else begin
      if (rx_payload_word_tvalid && rx_payload_word_tready) begin
        pl_hold_data <= rx_payload_word_tdata;
        pl_hold_v    <= 1'b1;
        pl_idle_cnt  <= '0;
      end else if (gear_emit && gear_tready) begin
        pl_hold_v    <= 1'b0;
        pl_idle_cnt  <= '0;
      end else if (pl_hold_v && !pl_idle_timeout) begin
        pl_idle_cnt  <= pl_idle_cnt + 1'b1;
      end
      if (gear_emit && gear_tready)
        out_word_cnt <= gear_tlast ? '0 : out_word_cnt + 1'b1;
    end
  end

  axis_words_to_nipc4_rx rx_words_to_nipc4_i (
    .clk      (axis_data_clk),
    .rst      (rx_core_rst),
    .s_tdata  (pl_hold_data),
    .s_tvalid (gear_emit),
    .s_tready (gear_tready),
    .s_tlast  (gear_tlast),
    .m_tdata  (s_out_axis_tdata),
    .m_tkeep  (s_out_axis_tkeep),
    .m_tvalid (s_out_axis_tvalid),
    .m_tready (s_out_axis_tready),
    .m_tlast  (s_out_axis_tlast)
  );

  assign s_out_axis_ttimestamp = 64'b0;
  assign s_out_axis_thas_time  = 1'b0;
  assign s_out_axis_tlength    = 16'b0;
  assign s_out_axis_teov       = 1'b0;
  assign s_out_axis_teob       = 1'b0;

endmodule // rfnoc_block_ofdm_rx_sl

`default_nettype wire
