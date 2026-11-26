// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
`default_nettype none
// Slices: the packer's 16-word groups -> datagrams as kbridge sends them, whole: 'KOD1' header, one 'KOW2' frame, 22
// groups: 361 words = 1444 bytes. Two make 361 64-bit words, the ring writer's frame. A group is taken only while the
// writer has room for a pair, so nothing is lost here (WB_PACK drops whole groups when its FIFO is full). When no
// datagram has been finished for 4 ms the open one is filled up with empty raw-snapshot groups (chunk 0xffff), which
// every reader of the format passes over: so a slow slice's samples don't wait.
module w8_framer #(parameter integer NCH = 14, parameter integer T_FILL = 491520) (
  input  wire        clk,
  input  wire        rst,                // also while the ring writer isn't running
  input  wire        room,
  input  wire [31:0] f_data,
  input  wire        f_valid,
  input  wire [10:0] f_count,
  output wire        f_ready,
  output reg         dg_start,           // a datagram begins: seq is read three clocks on
  input  wire [31:0] seq,
  output reg         o_valid,
  output reg         o_first,            // the first word of a pair
  output reg  [31:0] o_data
);
  localparam [2:0] IDLE = 0, HEAD = 1, NEXT = 2, GROUP = 3, FILL = 4, REST = 5;
  reg [2:0]  st;
  reg [3:0]  n;
  reg [4:0]  g;
  reg        odd;
  reg [18:0] t;
  reg [31:0] frame, index;
  reg        late = 1'b0, grp = 1'b0;         // grp: a group is waiting (as of the clock before)
  always @(posedge clk) begin late <= !rst && t != 0 && (late || t >= T_FILL); grp <= (f_count >= 16); end
  assign f_ready = (st == GROUP);
  always @(posedge clk) begin
    o_valid <= 1'b0; o_first <= 1'b0; dg_start <= 1'b0;
    if (rst) begin st <= IDLE; n <= 0; g <= 0; odd <= 0; t <= 0; frame <= 0; index <= 0; end
    else begin
      if (!late) t <= t + 1'b1;
      n <= n + 1'b1;
      case (st)
        IDLE: begin
          n <= 0;
          if ((grp || late) && (odd || room)) begin st <= HEAD; dg_start <= 1'b1; end
        end
        HEAD: begin
          o_valid <= (n >= 3); o_first <= (n == 3) && !odd;
          case (n)
            4'd3:  o_data <= 32'h31444F4B;                    // KOD1
            4'd4:  o_data <= seq;
            4'd5:  o_data <= {16'd1432, 16'd0};
            4'd6:  o_data <= 32'h32574F4B;                    // KOW2
            4'd7:  o_data <= frame;
            4'd8:  o_data <= NCH;
            4'd9:  o_data <= 32'd0;
            4'd10: o_data <= index;
            4'd11: begin o_data <= 32'd352; st <= NEXT; g <= 0; n <= 0; end
            default: ;
          endcase
        end
        NEXT: begin
          n <= (n == 0) ? 4'd1 : 4'd0;                          // (a clock for grp to see the last group gone)
          if (n != 0) begin if (grp) st <= GROUP; else if (late) st <= FILL; end
        end
        GROUP, FILL: begin
          o_valid <= 1'b1;
          o_data <= (st == GROUP) ? f_data : (n == 0) ? 32'hF1FFFFFF : 32'd0;
          if (n == 15) begin
            g <= g + 1'b1; st <= NEXT;
            if (g == 21) begin st <= REST; t <= 0; frame <= frame + 1'b1; index <= index + 32'd352; odd <= ~odd; end
          end
        end
        default: if (n == 15) st <= IDLE;                     // (the writer's room is a few clocks old)
      endcase
    end
  end
endmodule

// 32-bit words -> 64, the first in the low half
module w8_gear (
  input  wire        clk, rst,
  input  wire        i_valid, i_first,
  input  wire [31:0] i_data,
  output reg         o_valid, o_first,
  output reg  [63:0] o_data
);
  reg half, f; reg [31:0] lo;
  always @(posedge clk) begin
    o_valid <= 1'b0;
    if (rst) half <= 1'b0;
    else if (i_valid) begin
      if (i_first || !half) begin lo <= i_data; f <= i_first; half <= 1'b1; end
      else begin o_data <= {i_data, lo}; o_first <= f; o_valid <= 1'b1; half <= 1'b0; end
    end
  end
endmodule
`default_nettype wire
