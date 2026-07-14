//
// Copyright 2026 <author>
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

`default_nettype none

module axis_nipc4_to_words_rx (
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

  wire final_word = m_tvalid && m_tready && ({1'b0, index} == valid_count - 3'd1);

  assign s_tready = (valid_count == 3'd0) || final_word;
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

module axis_words_to_nipc4_rx (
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

`default_nettype wire

//-----------------------------------------------------------------------------
// SSR-2 variant: unpack a 128-bit beat (4 sc16 samples, contiguous tkeep)
// into PAIRS -- one tick carries samples {2k, 2k+1} (lane0 = earlier sample).
// A full beat yields 2 pair-ticks. An odd tkeep count would pad lane1 with
// zero; the radio always delivers whole beats (spp multiple of 8), so this
// only guards malformed test stimulus.
//-----------------------------------------------------------------------------
module axis_nipc4_to_pairs_rx (
  input  wire         clk,
  input  wire         rst,
  input  wire [127:0] s_tdata,
  input  wire [3:0]   s_tkeep,
  input  wire         s_tvalid,
  output wire         s_tready,
  output reg  [31:0]  m_tdata0,   // lane 0 = first/even sample of the pair
  output reg  [31:0]  m_tdata1,   // lane 1 = second/odd sample
  output wire         m_tvalid,
  input  wire         m_tready
);
  reg [127:0] data_reg    = 128'b0;
  reg [1:0]   pairs_left  = 2'd0;
  reg         index       = 1'b0;

  function automatic [1:0] count_pairs(input [3:0] keep);
    // contiguous keep from LSB: 0->0, 1..2->1, 3..4->2 pairs
    begin
      case (keep)
        4'b0000: count_pairs = 2'd0;
        4'b0001, 4'b0011: count_pairs = 2'd1;
        default: count_pairs = 2'd2;
      endcase
    end
  endfunction

  wire final_pair = m_tvalid && m_tready && ({1'b0, index} == pairs_left - 2'd1);
  assign s_tready = (pairs_left == 2'd0) || final_pair;
  assign m_tvalid = (pairs_left != 2'd0);

  always @* begin
    if (index == 1'b0) begin
      m_tdata0 = data_reg[31:0];
      m_tdata1 = data_reg[63:32];
    end else begin
      m_tdata0 = data_reg[95:64];
      m_tdata1 = data_reg[127:96];
    end
  end

  always @(posedge clk) begin
    if (rst) begin
      data_reg   <= 128'b0;
      pairs_left <= 2'd0;
      index      <= 1'b0;
    end else begin
      if (m_tvalid && m_tready) begin
        if ({1'b0, index} == pairs_left - 2'd1) begin
          pairs_left <= 2'd0;
          index      <= 1'b0;
        end else begin
          index <= 1'b1;
        end
      end
      if (s_tvalid && s_tready) begin
        data_reg   <= s_tdata;
        pairs_left <= count_pairs(s_tkeep);
        index      <= 1'b0;
      end
    end
  end
endmodule
