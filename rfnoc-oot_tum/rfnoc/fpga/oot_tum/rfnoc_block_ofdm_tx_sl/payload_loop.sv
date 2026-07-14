//
// Copyright 2026 <author>
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Module: payload_loop
//
// Description:
//
//   In-FPGA payload replay for gap-free continuous TX (see the instantiation
//   comment in rfnoc_block_ofdm_tx_sl.sv).
//
//     loop_en = 0: transparent dibit pass-through (normal host streaming).
//     loop_en = 1: the first DIBITS_PER_FRAME dibits from the host are passed
//                  through to the core AND recorded; once one full frame is
//                  captured (loop_captured asserts), the stored frame is
//                  replayed to the core circularly forever with no further
//                  host feed (the host stream is back-pressured).
//
//   Deasserting loop_en clears the captured state and returns to
//   pass-through.
//
//   NOTE: reconstructed 2026-07-09 from the block-level interface and the
//   documented behavior after the original (untracked) file was lost during
//   the 4096-core integration. Storage is a simple dual-port RAM
//   (DIBITS_PER_FRAME x 2, sync read) so it maps to block RAM.
//

`default_nettype none

module payload_loop #(
  parameter int DIBITS_PER_FRAME = 29700
)(
  input  wire       clk,
  input  wire       rst,
  input  wire       loop_en,
  // Host-side dibit stream (from axis_dibit_unpack)
  input  wire [1:0] s_dibit,
  input  wire       s_dvalid,
  output wire       s_dready,
  // Core-side dibit stream (to the OFDM_Transmitter payload input)
  output wire [1:0] m_dibit,
  output wire       m_dvalid,
  input  wire       m_dready,
  // Status: one full frame captured, replay active when loop_en
  output wire       loop_captured
);

  localparam int AW = $clog2(DIBITS_PER_FRAME);

  reg [1:0] mem [0:DIBITS_PER_FRAME-1];
  reg [AW-1:0] wr_ptr   = '0;
  reg [AW-1:0] rd_ptr   = '0;
  reg          captured = 1'b0;

  assign loop_captured = captured;

  //---------------------------------------------------------------------------
  // Replay read path: synchronous RAM read with a one-entry output register
  // (skid) so the RAM maps to BRAM and the AXI-Stream handshake holds data
  // stable while m_dready is low.
  //---------------------------------------------------------------------------
  reg  [1:0] rd_data  = '0;
  reg        rd_valid = 1'b0;
  wire       replaying = loop_en && captured;
  // Fetch the next dibit whenever the output register is empty or draining.
  wire       rd_fetch  = replaying && (!rd_valid || m_dready);

  always @(posedge clk) begin
    if (rst) begin
      rd_valid <= 1'b0;
      rd_ptr   <= '0;
    end else if (!replaying) begin
      rd_valid <= 1'b0;
      rd_ptr   <= '0;
    end else if (rd_fetch) begin
      rd_data  <= mem[rd_ptr];
      rd_valid <= 1'b1;
      rd_ptr   <= (rd_ptr == DIBITS_PER_FRAME-1) ? '0 : rd_ptr + 1'b1;
    end
  end

  //---------------------------------------------------------------------------
  // Capture path: while loop_en and not yet captured, host dibits pass through
  // to the core and are recorded on each ACCEPTED transfer, so the recorded
  // frame is exactly the frame the core consumed.
  //---------------------------------------------------------------------------
  wire pass_accept = s_dvalid && m_dready && !replaying;

  always @(posedge clk) begin
    if (rst) begin
      wr_ptr   <= '0;
      captured <= 1'b0;
    end else if (!loop_en) begin
      wr_ptr   <= '0;
      captured <= 1'b0;
    end else if (loop_en && !captured && pass_accept) begin
      mem[wr_ptr] <= s_dibit;
      if (wr_ptr == DIBITS_PER_FRAME-1) begin
        wr_ptr   <= '0;
        captured <= 1'b1;
      end else begin
        wr_ptr <= wr_ptr + 1'b1;
      end
    end
  end

  //---------------------------------------------------------------------------
  // Stream mux
  //---------------------------------------------------------------------------
  assign m_dibit  = replaying ? rd_data  : s_dibit;
  assign m_dvalid = replaying ? rd_valid : s_dvalid;
  // Back-pressure the host while replaying (no further host feed consumed).
  assign s_dready = replaying ? 1'b0 : m_dready;

endmodule

`default_nettype wire
