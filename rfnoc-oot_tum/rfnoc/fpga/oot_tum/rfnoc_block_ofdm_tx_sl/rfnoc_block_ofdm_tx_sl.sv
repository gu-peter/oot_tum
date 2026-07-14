//
// Copyright 2026 <author>
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Module: rfnoc_block_ofdm_tx_sl
//
// Description:
//
//   <Add block description here>
//
// Parameters:
//
//   THIS_PORTID : Control crossbar port to which this block is connected
//   CHDR_W      : AXIS-CHDR data bus width
//   MTU         : Maximum transmission unit (i.e., maximum packet size in
//                 CHDR words is 2**MTU).
//

`default_nettype none

module rfnoc_block_ofdm_tx_sl #(
  parameter [9:0] THIS_PORTID     = 10'd0,
  parameter       CHDR_W          = 64,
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
  // Data Stream to User Logic: txPayload. X4_400 uses a 128-bit CHDR bus, so
  // the RFNoC shell presents four 32-bit packed items per beat (ITEM_W=32,
  // NIPC=4). A local gearbox feeds those items one-by-one to axis_dibit_unpack.
  wire [32*4-1:0]    m_txPayload_axis_tdata;
  wire [4-1:0]       m_txPayload_axis_tkeep;
  wire               m_txPayload_axis_tlast;
  (* mark_debug = "true" *) wire               m_txPayload_axis_tvalid;
  (* mark_debug = "true" *) wire               m_txPayload_axis_tready;
  wire [63:0]        m_txPayload_axis_ttimestamp;
  wire               m_txPayload_axis_thas_time;
  wire [15:0]        m_txPayload_axis_tlength;
  wire               m_txPayload_axis_teov;
  wire               m_txPayload_axis_teob;
  // Data Stream from User Logic: txData
  (* mark_debug = "true" *) wire [32*4-1:0]    s_txData_axis_tdata;
  wire [4-1:0]       s_txData_axis_tkeep;
  wire               s_txData_axis_tlast;
  (* mark_debug = "true" *) wire               s_txData_axis_tvalid;
  (* mark_debug = "true" *) wire               s_txData_axis_tready;
  wire [63:0]        s_txData_axis_ttimestamp;
  wire               s_txData_axis_thas_time;
  wire [15:0]        s_txData_axis_tlength;
  wire               s_txData_axis_teov;
  wire               s_txData_axis_teob;

  //---------------------------------------------------------------------------
  // ~251 MHz Data-Path Clock Generation (run SLIGHTLY FASTER than the radio)
  //---------------------------------------------------------------------------
  //
  // ROOT CAUSE (confirmed 2026-06-28): the OFDM data path (ce_250) and the radio
  // DAC run on INDEPENDENT clock trees -- ce_250 is MMCM-derived from the 266.667
  // MHz BSP 'ce_clk' (Zynq-PS pl_clk200); the DAC runs on radio_clk (RFDC/LMK
  // pll_ref_clk). At exactly 250 MHz they beat: ce_250 is ~0.4 ppm SLOW vs the
  // DAC, so the radio TX FIFO_tx slowly drains -> ~92 underflows/s -> the one-shot
  // ofdm_rx grid slips after ~321 frames.
  //
  // Fix: generate ce_250 at ~251 MHz -- slightly FASTER than the 250 MHz DAC.
  // ofdm_tx then always produces samples AHEAD of the DAC; RFNoC TX flow control
  // (clk_enable / tready backpressure) paces the on-air rate back to exactly 250,
  // so the radio TX FIFO_tx never drains -> no underflow. Sample VALUES are clock-
  // independent (digital pipeline), so the on-air waveform is unchanged. ce_250
  // stays MMCM-FROM-ce (same Zynq-PS source as ce, fixed ratio), keeping the
  // core's ce<->ce_250 gearbox coherent -- feeding ce_250 from the radio clock
  // instead makes the two drift and CORRUPTS the core (verified: garbage output).
  // +0.4% (251) is huge margin over the 0.4 ppm deficit and well under the
  // ~253-266 MHz timing ceiling (300 MHz failed P&R).
  //
  //   VCO    = 266.667 MHz * 3.750        = 1000.0 MHz   (in 800-1600 range)
  //   ce_250 = VCO / 4.0                  =  250.0 MHz   (BASELINE: restored 250;
  //   running it faster than 250 corrupts the core -- see memory; clocking rework TBD)
  //
  // The feedback is buffered through a BUFG (CLKFBOUT -> BUFG -> CLKFBIN); the
  // MMCM is free-running (RST tied 0) so the NoC-shell ce_250_rst synchronizer
  // keeps working; downstream logic is held off via ce_250_locked until lock.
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

  noc_shell_ofdm_tx_sl #(
    .CHDR_W              (CHDR_W),
    .THIS_PORTID         (THIS_PORTID),
    .MTU                 (MTU)
  ) noc_shell_ofdm_tx_sl_i (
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
    // Data Stream to User Logic: txPayload
    .m_txPayload_axis_tdata      (m_txPayload_axis_tdata),
    .m_txPayload_axis_tkeep      (m_txPayload_axis_tkeep),
    .m_txPayload_axis_tlast      (m_txPayload_axis_tlast),
    .m_txPayload_axis_tvalid     (m_txPayload_axis_tvalid),
    .m_txPayload_axis_tready     (m_txPayload_axis_tready),
    .m_txPayload_axis_ttimestamp (m_txPayload_axis_ttimestamp),
    .m_txPayload_axis_thas_time  (m_txPayload_axis_thas_time),
    .m_txPayload_axis_tlength    (m_txPayload_axis_tlength),
    .m_txPayload_axis_teov       (m_txPayload_axis_teov),
    .m_txPayload_axis_teob       (m_txPayload_axis_teob),
    // Data Stream from User Logic: txData
    .s_txData_axis_tdata      (s_txData_axis_tdata),
    .s_txData_axis_tkeep      (s_txData_axis_tkeep),
    .s_txData_axis_tlast      (s_txData_axis_tlast),
    .s_txData_axis_tvalid     (s_txData_axis_tvalid),
    .s_txData_axis_tready     (s_txData_axis_tready),
    .s_txData_axis_ttimestamp (s_txData_axis_ttimestamp),
    .s_txData_axis_thas_time  (s_txData_axis_thas_time),
    .s_txData_axis_tlength    (s_txData_axis_tlength),
    .s_txData_axis_teov       (s_txData_axis_teov),
    .s_txData_axis_teob       (s_txData_axis_teob),

    //---------------------------
    // RFNoC Backend Interface
    //---------------------------
    .rfnoc_core_config   (rfnoc_core_config),
    .rfnoc_core_status   (rfnoc_core_status)
  );

  //---------------------------------------------------------------------------
  // User Logic
  //---------------------------------------------------------------------------

  // < Replace this section with your logic >

  // Data-path reset for the 250 MHz (ce_250) domain. Combine the NoC-shell
  // ce_250 reset with the MMCM lock status so the OFDM core and its
  // axis-domain synchronizer stay in reset until the 250 MHz clock is stable.
  wire axis_data_rst_locked = axis_data_rst | ~ce_250_locked;

  //---------------------------------------------------------------------------
  // Registers
  //---------------------------------------------------------------------------
  //
  // REG_TX_PAYLOAD_READY is a read-only status register. It tells the host
  // whether the txPayload input is ready to accept more data, i.e., whether
  // new input samples may be flushed into the block.
  //
  // m_txPayload_axis_tready lives in the axis_data_clk (ce) domain, while
  // ctrlport registers live in the ctrlport_clk (rfnoc_chdr) domain, so the
  // status bit is passed through a synchronizer.
  //
  //---------------------------------------------------------------------------

  localparam REG_TX_PAYLOAD_READY_ADDR = 0;
  localparam REG_ENABLE_ADDR           = 1;
  localparam REG_LOOP_ENABLE_ADDR      = 2;
  localparam REG_LOOP_CAPTURED_ADDR    = 3;

  wire txPayloadReady;
  wire core_pl_ready;          // OFDM core txPayloadReady (low = >=1 frame buffered)
  reg  reg_enable = 1'b0;
  wire enable_axis_clk;
  reg  reg_loop_enable = 1'b0; // 1 = capture one frame then replay it in-FPGA forever
  wire loop_en_axis_clk;
  wire loop_captured_axis_clk;
  wire loop_captured_ctrl_clk;

  synchronizer #(
    .WIDTH            (1),
    .STAGES           (2),
    .INITIAL_VAL      (1'b0),
    .FALSE_PATH_TO_IN (1)
  ) txPayloadReady_sync_i (
    .clk (ctrlport_clk),
    .rst (ctrlport_rst),
    .in  (core_pl_ready),
    .out (txPayloadReady)
  );

  synchronizer #(
    .WIDTH            (1),
    .STAGES           (2),
    .INITIAL_VAL      (1'b0),
    .FALSE_PATH_TO_IN (1)
  ) enable_sync_i (
    .clk (axis_data_clk),
    .rst (axis_data_rst_locked),
    .in  (reg_enable),
    .out (enable_axis_clk)
  );

  synchronizer #(
    .WIDTH            (1),
    .STAGES           (2),
    .INITIAL_VAL      (1'b0),
    .FALSE_PATH_TO_IN (1)
  ) loop_en_sync_i (
    .clk (axis_data_clk),
    .rst (axis_data_rst_locked),
    .in  (reg_loop_enable),
    .out (loop_en_axis_clk)
  );

  synchronizer #(
    .WIDTH            (1),
    .STAGES           (2),
    .INITIAL_VAL      (1'b0),
    .FALSE_PATH_TO_IN (1)
  ) loop_captured_sync_i (
    .clk (ctrlport_clk),
    .rst (ctrlport_rst),
    .in  (loop_captured_axis_clk),
    .out (loop_captured_ctrl_clk)
  );

  always @(posedge ctrlport_clk) begin
    if (ctrlport_rst) begin
      m_ctrlport_resp_ack <= 1'b0;
      reg_enable          <= 1'b0;
      reg_loop_enable     <= 1'b0;
    end else begin
      // Default assignment
      m_ctrlport_resp_ack <= 1'b0;

      // Handle read requests
      if (m_ctrlport_req_rd) begin
        case (m_ctrlport_req_addr)
          REG_TX_PAYLOAD_READY_ADDR: begin
            m_ctrlport_resp_ack  <= 1'b1;
            m_ctrlport_resp_data <= {31'b0, txPayloadReady};
          end
          REG_ENABLE_ADDR: begin
            m_ctrlport_resp_ack  <= 1'b1;
            m_ctrlport_resp_data <= {31'b0, reg_enable};
          end
          REG_LOOP_ENABLE_ADDR: begin
            m_ctrlport_resp_ack  <= 1'b1;
            m_ctrlport_resp_data <= {31'b0, reg_loop_enable};
          end
          REG_LOOP_CAPTURED_ADDR: begin
            m_ctrlport_resp_ack  <= 1'b1;
            m_ctrlport_resp_data <= {31'b0, loop_captured_ctrl_clk};
          end
        endcase
      end

      // Handle write requests
      if (m_ctrlport_req_wr) begin
        case (m_ctrlport_req_addr)
          REG_ENABLE_ADDR: begin
            m_ctrlport_resp_ack <= 1'b1;
            reg_enable          <= m_ctrlport_req_data[0];
          end
          REG_LOOP_ENABLE_ADDR: begin
            m_ctrlport_resp_ack <= 1'b1;
            reg_loop_enable     <= m_ctrlport_req_data[0];
          end
        endcase
      end
    end
  end

  //---------------------------------------------------------------------------
  // OFDM Transmitter
  //---------------------------------------------------------------------------
  //
  // txPayload carries 2 bits per clock cycle (one QPSK symbol's worth of
  // payload bits). txData carries the modulated I/Q samples, with I in the
  // upper 16 bits and Q in the lower 16 bits (sc16 convention).
  //
  //---------------------------------------------------------------------------

  //---------------------------------------------------------------------------
  // Frame-gated enable (one full frame at a time)
  //---------------------------------------------------------------------------
  //
  // The tx_OFDM_Transmitter core is free-running: once 'enable' is high its
  // Frame_Counter_tx advances every (clk_enable & enable) cycle, and the data
  // resource elements pop the internal payload FIFO_tx. If that FIFO_tx underruns
  // mid-frame (the host cannot sustain a gap-free payload stream), the core
  // modulates stale samples -- the data symbols come out corrupted while the
  // payload-independent sync/reference symbols stay correct (observed on
  // hardware via the loopback ramp/constant tests).
  //
  // Fix: only let the core run while a *full frame* of payload is buffered.
  // FWFT_FIFO_tx drives txPayloadReady low once occupancy reaches one frame
  // (fwft_logic_num_o >= 29700), so ~core_pl_ready means "a complete
  // frame is queued". The core's 'enable' input *holds* the Frame_Counter_tx when
  // low (it does not gate the payload push), so we can pause/resume the framer
  // at frame boundaries without losing buffered payload. We mirror the core's
  // Frame_Counter_tx here -- identical advance condition (clk_enable & enable) and
  // reset -- so we know exactly when its framer sits at a frame boundary, and
  // gate 'enable' to start a frame only when one is fully buffered. Because a
  // frame consumes exactly one frame of payload (9 data symbols x 3300 = 29700)
  // and we start with that buffered, the FIFO_tx can never underrun mid-frame.
  //
  // Frame geometry mirrors Frame_Counter_tx: subcarrier counter wraps at 4376
  // (RE/symbol = FFT 4096 + CP 280), symbol counter wraps at 14 (symbols/frame).
  localparam int RE_PER_SYM    = 4376;
  localparam int SYM_PER_FRAME = 14;

  // Payload stream into the core, expanded from the 32-bit packed item by
  // axis_dibit_unpack (instantiated just before the core, below).
  localparam int DIBITS_PER_FRAME = 9*3300;            // 29700 data dibits/frame
  (* mark_debug = "true" *) wire [1:0] pl_dibit;        // dibit into the core (loop out)
  (* mark_debug = "true" *) wire       pl_dvalid;       // dibit valid into the core
  wire [1:0] up_dibit;                                   // axis_dibit_unpack -> payload_loop
  wire       up_dvalid;
  wire       up_dready;                                  // payload_loop -> unpacker ready
  wire [31:0] payload_word_tdata;
  wire        payload_word_tvalid;
  wire        payload_word_tready;
  wire [31:0] txData_word_tdata;
  wire        txData_word_tvalid;
  wire        txData_word_tready;
  wire        txData_word_tlast;

  wire frame_buffered = ~core_pl_ready;                // occupancy >= one frame
  (* mark_debug = "true" *) reg  run_frame = 1'b0;     // gated core enable
  // Same advance condition as the core's Frame_Counter_tx (enb & enable).
  wire core_advance = txData_word_tready & run_frame;

  // ILA: mirror counters give the RE/symbol position so a capture can be lined
  // up with which subcarrier/symbol each consumed payload byte belongs to.
  (* mark_debug = "true" *) reg [12:0] re_mirror  = '0;  // mirrors subcarrier_counter (0..4375)
  (* mark_debug = "true" *) reg [7:0]  sym_mirror = '0;  // mirrors ofdm_symbol_counter (0..13)
  wire last_re_of_frame = (re_mirror == RE_PER_SYM-1) &&
                          (sym_mirror == SYM_PER_FRAME-1);

  always @(posedge axis_data_clk) begin
    if (axis_data_rst_locked) begin
      re_mirror  <= '0;
      sym_mirror <= '0;
    end else if (core_advance) begin
      if (re_mirror == RE_PER_SYM-1) begin
        re_mirror  <= '0;
        sym_mirror <= (sym_mirror == SYM_PER_FRAME-1) ? '0 : sym_mirror + 1'b1;
      end else begin
        re_mirror <= re_mirror + 1'b1;
      end
    end
  end

  always @(posedge axis_data_clk) begin
    if (axis_data_rst_locked) begin
      run_frame <= 1'b0;
    end else if (!enable_axis_clk) begin
      run_frame <= 1'b0;                       // host disabled: pause
    end else if (!run_frame) begin
      run_frame <= frame_buffered;             // start a frame once one is queued
    end else if (core_advance && last_re_of_frame) begin
      // Continue only if the next frame is queued -- EXCEPT in loop mode, where the
      // in-FPGA payload_loop guarantees an endless payload supply (it refills the
      // core's 1-frame FIFO_tx at up to 1 dibit/cycle, faster than the <=0.71/cycle
      // data-symbol consumption). Without this, the gating would stall run_frame
      // whenever the core FIFO_tx momentarily dips to its 1-frame threshold at a frame
      // boundary -- re-filling the modulator pipeline and punching a TX underflow
      // every frame even though payload is always available (observed on HW).
      run_frame <= frame_buffered | loop_en_axis_clk;
    end
  end

  // The tx_OFDM_Transmitter core has no output-ready (txData backpressure) port: it
  // free-runs and asserts txValid whenever it has a sample. Its only stall input
  // is clk_enable. The core now runs in the ce_250 domain (250 MHz, generated by
  // the MMCM above) so its nominal sample rate matches the downstream radio's
  // 250 MHz. Even so, the core's output is bursty (gaps for CP insertion / frame
  // structure), so AXI-Stream backpressure is still required: gating clk_enable
  // with s_txData_axis_tready freezes the whole core (output and payload
  // consumption) whenever the output FIFO_tx is full. No combinational loop:
  // s_txData_axis_tready comes from the registered FIFO_tx fullness, not from
  // txValid. 'enable' is the frame-gated run_frame (see above).
  // Split each X4_400 128-bit data beat into four 32-bit packed payload words.
  axis_nipc4_to_words payload_nipc4_to_words_i (
    .clk      (axis_data_clk),
    .rst      (axis_data_rst_locked),
    .s_tdata  (m_txPayload_axis_tdata),
    .s_tkeep  (m_txPayload_axis_tkeep),
    .s_tvalid (m_txPayload_axis_tvalid),
    .s_tready (m_txPayload_axis_tready),
    .m_tdata  (payload_word_tdata),
    .m_tvalid (payload_word_tvalid),
    .m_tready (payload_word_tready)
  );

  // Expand each 32-bit packed payload word (16 dibits) into the core's
  // 1-dibit-per-cycle stream, dropping the per-frame pad so exactly
  // DIBITS_PER_FRAME dibits reach the core per frame. The unpacker's input-ready
  // backpressures the NoC shell; the core's txPayloadReady (core_pl_ready)
  // backpressures the unpacker.
  axis_dibit_unpack #(
    .DIBITS_PER_FRAME (DIBITS_PER_FRAME)
  ) dibit_unpack_i (
    .clk      (axis_data_clk),
    .rst      (axis_data_rst_locked),
    .s_tdata  (payload_word_tdata),
    .s_tvalid (payload_word_tvalid),
    .s_tready (payload_word_tready),
    .m_dibit  (up_dibit),
    .m_dvalid (up_dvalid),
    .m_dready (up_dready)
  );

  // In-FPGA payload replay (gap-free continuous TX). loop_en=0 -> transparent
  // pass-through (normal host streaming). loop_en=1 -> capture one frame from the
  // host then replay it forever to the core with NO further host feed, so there is
  // no feed jitter / FIFO_tx underrun / run_frame stall -> the radio never underflows
  // and the one-shot ofdm_rx holds lock indefinitely (waveform = periodic frame).
  payload_loop #(
    .DIBITS_PER_FRAME (DIBITS_PER_FRAME)
  ) payload_loop_i (
    .clk      (axis_data_clk),
    .rst      (axis_data_rst_locked),
    .loop_en  (loop_en_axis_clk),
    .s_dibit  (up_dibit),
    .s_dvalid (up_dvalid),
    .s_dready (up_dready),
    .m_dibit  (pl_dibit),
    .m_dvalid (pl_dvalid),
    .m_dready (core_pl_ready),
    .loop_captured (loop_captured_axis_clk)
  );

  tx_OFDM_Transmitter ofdm_transmitter_i (
    .clk            (axis_data_clk),
    .reset          (axis_data_rst_locked),
    .clk_enable     (txData_word_tready),
    .enable         (run_frame),
    // The regenerated core types these ports int16 but casts them to their
    // bit 0 internally (FWFT_FIFO_tx Cast_To_Boolean) -- the payload is still one
    // dibit per push.
    .txPayload_0    ({15'b0, pl_dibit[0]}),
    .txPayload_1    ({15'b0, pl_dibit[1]}),
    // Gate the payload-push with the AXI-Stream handshake. The OFDM core's
    // internal FWFT FIFO_tx pushes on txPayloadValid alone and only honors
    // backpressure via txPayloadReady on its output. Without this gating the
    // FIFO_tx keeps accepting the upstream-held word every cycle while ready is
    // low, pinning its occupancy at the full threshold so txPayloadReady never
    // re-asserts. ANDing valid with ready makes a sample push only when the
    // FIFO_tx has room (proper AXI-Stream flow control).
    .txPayloadValid (pl_dvalid & core_pl_ready),
    .ce_out         (),
    .txData_re      (txData_word_tdata[31:16]),
    .txData_im      (txData_word_tdata[15:0]),
    .txValid        (txData_word_tvalid),
    .txPayloadReady (core_pl_ready)
  );

  // Packetize the OFDM output stream. The output framer (axis_data_to_chdr,
  // SIDEBAND_AT_END) frames a CHDR packet for every input packet, delimited by
  // s_axis_tlast. Since the OFDM transmitter does not emit a packet boundary,
  // count valid output samples and assert tlast every OUT_SPP samples so the
  // framer produces fixed-size CHDR packets.
  //
  // OUT_SPP must stay within the MTU (2**MTU CHDR words; with CHDR_W=128 and a
  // 32-bit item that is 2**MTU * 4 items, i.e. 4096 for MTU=10). Larger packets
  // mean less per-packet header/handshake overhead, so the downstream radio --
  // which consumes a sample every cycle at its fixed rate -- is far less likely
  // to see inter-packet delivery gaps and underflow.
  //
  // OUT_SPP must also DIVIDE the per-frame output length (14 syms x 4376 =
  // 61264 samples) so a frame ends exactly on a packet boundary. Since this
  // framer only closes a packet on the OUT_SPP-th sample (no frame-boundary
  // tlast), a frame whose length is not a multiple of OUT_SPP leaves a partial
  // final packet stranded in the framer (never sent), starving the consumer.
  //
  // OUT_SPP must ALSO be a multiple of 4 (items per 128-bit CHDR beat). A
  // packet whose final beat is partial (tkeep < 4'hF) is fine for host-bound
  // streams, but the REPLAY block's DRAM interface is beat-quantized: it
  // stores whole 128-bit words, so the tkeep-invalid items of a partial final
  // beat are recorded as junk samples. With the old OUT_SPP=1094 (273.5
  // beats) replay injected 2 junk samples per packet = 112 per frame,
  // tearing the played-back waveform (ofdm_rx could never sync; verified on
  // HW via the tx_replay_path debug image: stripping 2 words per stored 1096
  // recovered the golden waveform to +-1 LSB).
  // 61264 = 2^4 * 7 * 547. NOTE: 4*547 = 2188 items (8752 B) satisfies the
  // beat/divisor constraints on paper but FAILED on hardware (replay record
  // fullness stayed 0 -- packets vanished between the framer and replay;
  // exact mechanism unresolved, but the resolved edge payload limit was
  // 8128 B and the replay record FIFO is 512 mem words = 8192 B, both
  // smaller than 8752 B). Stay comfortably below all of those: the largest
  // remaining beat-aligned divisor is 16*7 = 112 items (28 beats, 448 B),
  // 547 packets per frame (~3.5% CHDR header overhead -- irrelevant, since
  // both the record path at <=250 MS/s and the CHDR bus at 3.2 GB/s have
  // ample margin).
  localparam int OUT_SPP = 112;

  reg [$clog2(OUT_SPP)-1:0] out_samp_cnt = '0;
  always @(posedge axis_data_clk) begin
    if (axis_data_rst_locked) begin
      out_samp_cnt <= '0;
    end else if (txData_word_tvalid && txData_word_tready) begin
      out_samp_cnt <= (out_samp_cnt == OUT_SPP-1) ? '0 : out_samp_cnt + 1'b1;
    end
  end

  assign txData_word_tlast        = (out_samp_cnt == OUT_SPP-1);

  axis_words_to_nipc4 txData_words_to_nipc4_i (
    .clk      (axis_data_clk),
    .rst      (axis_data_rst_locked),
    .s_tdata  (txData_word_tdata),
    .s_tvalid (txData_word_tvalid),
    .s_tready (txData_word_tready),
    .s_tlast  (txData_word_tlast),
    .m_tdata  (s_txData_axis_tdata),
    .m_tkeep  (s_txData_axis_tkeep),
    .m_tvalid (s_txData_axis_tvalid),
    .m_tready (s_txData_axis_tready),
    .m_tlast  (s_txData_axis_tlast)
  );

  assign s_txData_axis_ttimestamp = 64'b0;
  assign s_txData_axis_thas_time  = 1'b0;
  assign s_txData_axis_tlength    = 16'b0;
  assign s_txData_axis_teov       = 1'b0;
  assign s_txData_axis_teob       = 1'b0;

  //---------------------------------------------------------------------------
  // ILA debug core (ce_250 / axis_data_clk domain)
  //---------------------------------------------------------------------------
  // Localizes the data-dependent payload corruption. A constant/periodic payload
  // comes through correct on hardware, but an arbitrary (golden) payload yields
  // random, non-deterministic data subcarriers -- so the payload bits the core
  // consumes diverge from what was fed. Capture those bits in-situ:
  //   probe0 = unpacked dibit into the core, probe1/2 = dibit valid/ready (a
  //   dibit is consumed when both are high). probe3..5 = core output +
  //   backpressure (clk_enable = s_txData_axis_tready). probe6 = run_frame
  //   (gated enable). probe7/8 = RE/symbol position, so each consumed dibit maps
  //   to its subcarrier/symbol. Trigger on run_frame rising (frame start); the
  //   consumed-dibit sequence (probe0 when probe1 && probe2) should equal the
  //   fed payload dibits.
  ila_0 u_ila_txpayload (
    .clk    (axis_data_clk),
    .probe0 (pl_dibit),
    .probe1 (pl_dvalid),
    .probe2 (core_pl_ready),
    .probe3 (txData_word_tdata),
    .probe4 (txData_word_tvalid),
    .probe5 (txData_word_tready),
    .probe6 (run_frame),
    .probe7 (re_mirror),
    .probe8 (sym_mirror)
  );

endmodule // rfnoc_block_ofdm_tx_sl

//------------------------------------------------------------------------------
// Local AXI-Stream adapters
//------------------------------------------------------------------------------

module axis_nipc4_to_words (
  input  wire         clk,
  input  wire         rst,
  input  wire [127:0] s_tdata,
  input  wire [3:0]   s_tkeep,
  input  wire         s_tvalid,
  output wire         s_tready,
  output reg  [31:0]  m_tdata,
  output wire         m_tvalid,
  input  wire         m_tready
);

  reg [127:0] data_reg = 128'b0;
  reg [2:0]   valid_count = 3'd0;
  reg [1:0]   index = 2'd0;

  function automatic [2:0] count_keep(input [3:0] keep);
    begin
      count_keep = {2'b0, keep[0]} + {2'b0, keep[1]} +
                   {2'b0, keep[2]} + {2'b0, keep[3]};
    end
  endfunction

  assign s_tready = (valid_count == 3'd0);
  assign m_tvalid = (valid_count != 3'd0);

  always @* begin
    case (index)
      2'd0: m_tdata = data_reg[31:0];
      2'd1: m_tdata = data_reg[63:32];
      2'd2: m_tdata = data_reg[95:64];
      default: m_tdata = data_reg[127:96];
    endcase
  end

  always @(posedge clk) begin
    if (rst) begin
      data_reg    <= 128'b0;
      valid_count <= 3'd0;
      index       <= 2'd0;
    end else begin
      if (m_tvalid && m_tready) begin
        if ({1'b0, index} == valid_count - 3'd1) begin
          valid_count <= 3'd0;
          index       <= 2'd0;
        end else begin
          index <= index + 1'b1;
        end
      end

      if (s_tvalid && s_tready) begin
        data_reg    <= s_tdata;
        valid_count <= count_keep(s_tkeep);
        index       <= 2'd0;
      end
    end
  end

endmodule

module axis_words_to_nipc4 (
  input  wire         clk,
  input  wire         rst,
  input  wire [31:0]  s_tdata,
  input  wire         s_tvalid,
  output wire         s_tready,
  input  wire         s_tlast,
  output wire [127:0] m_tdata,
  output wire [3:0]   m_tkeep,
  output wire         m_tvalid,
  input  wire         m_tready,
  output wire         m_tlast
);

  reg [127:0] data_reg = 128'b0;
  reg [3:0]   keep_reg = 4'b0000;
  reg [1:0]   count = 2'd0;

  reg [127:0] data_next;
  reg [3:0]   keep_next;
  wire        final_word = (count == 2'd3) || s_tlast;

  always @* begin
    data_next = data_reg;
    keep_next = keep_reg;
    case (count)
      2'd0: begin
        data_next[31:0] = s_tdata;
        keep_next[0]    = 1'b1;
      end
      2'd1: begin
        data_next[63:32] = s_tdata;
        keep_next[1]     = 1'b1;
      end
      2'd2: begin
        data_next[95:64] = s_tdata;
        keep_next[2]     = 1'b1;
      end
      default: begin
        data_next[127:96] = s_tdata;
        keep_next[3]      = 1'b1;
      end
    endcase
  end

  assign s_tready = (!final_word) || m_tready;
  assign m_tvalid = s_tvalid && final_word;
  assign m_tdata  = data_next;
  assign m_tkeep  = keep_next;
  assign m_tlast  = s_tlast;

  always @(posedge clk) begin
    if (rst) begin
      data_reg <= 128'b0;
      keep_reg <= 4'b0000;
      count    <= 2'd0;
    end else if (s_tvalid && s_tready) begin
      if (final_word) begin
        data_reg <= 128'b0;
        keep_reg <= 4'b0000;
        count    <= 2'd0;
      end else begin
        data_reg <= data_next;
        keep_reg <= keep_next;
        count    <= count + 1'b1;
      end
    end
  end

endmodule

module axis_dibit_unpack #(
  parameter int DIBITS_PER_FRAME = 4560
) (
  input  wire        clk,
  input  wire        rst,

  // Packed 32-bit payload words (16 dibits each, dibit p at [2*p +: 2]).
  input  wire [31:0] s_tdata,
  input  wire        s_tvalid,
  output wire        s_tready,

  // Dibit stream to the tx_OFDM_Transmitter core.
  output wire [1:0]  m_dibit,
  output wire        m_dvalid,
  input  wire        m_dready
);

  localparam int FC_W = $clog2(DIBITS_PER_FRAME);

  reg  [31:0]     sr       = '0;
  reg  [4:0]      cnt      = '0;
  reg  [FC_W-1:0] fcnt     = '0;
  reg             draining = 1'b0;

  wire word_empty = (cnt == 5'd0);

  assign s_tready = word_empty;
  assign m_dibit  = sr[1:0];
  assign m_dvalid = (cnt != 5'd0) && !draining;

  wire load = s_tvalid && s_tready;
  wire emit = m_dvalid && m_dready;
  wire skip = (cnt != 5'd0) && draining;

  always @(posedge clk) begin
    if (rst) begin
      sr       <= '0;
      cnt      <= '0;
      fcnt     <= '0;
      draining <= 1'b0;
    end else if (load) begin
      sr       <= s_tdata;
      cnt      <= 5'd16;
      draining <= 1'b0;
    end else if (emit) begin
      sr  <= sr >> 2;
      cnt <= cnt - 1'b1;
      if (fcnt == DIBITS_PER_FRAME[FC_W-1:0] - 1'b1) begin
        fcnt     <= '0;
        draining <= 1'b1;
      end else begin
        fcnt <= fcnt + 1'b1;
      end
    end else if (skip) begin
      sr  <= sr >> 2;
      cnt <= cnt - 1'b1;
    end
  end

endmodule

`default_nettype wire
