// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
`default_nettype none
// The whole-band stream: 18-bit samples (w8_dec2: quarters of an ADC step) -> 'HLW1' datagrams, the format of the
// Hermes-Lite 2's wideband mode (hermeslite2 gateware/PROTOCOL.md section 7), as 32-bit little-endian words:
//   0 'KOD1'  1 datagram number  2 {length - 12, 0}  3 'HLW1'  4 ADC status  5 tick[31:0]  6 {flags, bits, tick[47:32]}
//   7 block number  8 words that follow (357)  9.. 816 samples of 14 bits, end to end, each word's top bit first
// 366 words = 1464 bytes. What differs from the HL2: 14 bits; the tick counts samples of this stream (two ADC clocks
// each), so a block's tick is still the last one's plus its samples; and the flags:
//   [0] 0  [1] 1 (real samples)  [4:2] e: a sample is mantissa << e, full scale 2^17  [5] 1: decimated by 2
//   [6] the upper half of the ADC's band  [7] the test counter
module w8_hlw1 (
  input  wire               clk,
  input  wire               rst,
  input  wire               test,
  input  wire               hi,
  input  wire               x_stb,       // at most every second clock
  input  wire signed [17:0] x,
  input  wire [31:0]        status,
  output reg                dg_start,    // a datagram begins: seq is read three clocks on
  input  wire [31:0]        seq,
  output reg                o_valid,
  output reg                o_first,
  output reg  [31:0]        o_data
);
  localparam [9:0] NS = 10'd816;
  (* ram_style = "block" *) reg signed [17:0] mem [0:2047];
  reg        bank;
  reg [9:0]  wi;
  reg [16:0] acc_or;
  reg [2:0]  ex_q;
  reg [47:0] tick, tick0, tick_q;
  reg [13:0] cnt;
  reg [31:0] blk;
  reg        test_w, test_q, hi_w, hi_q, go;
  wire signed [17:0] xs = test_w ? {{4{cnt[13]}}, cnt} : x;
  wire [16:0] mag = (xs[17] ? ~xs[16:0] : xs[16:0]) | (wi == 0 ? 17'd0 : acc_or);
  wire [2:0]  e = mag[16] ? 3'd4 : mag[15] ? 3'd3 : mag[14] ? 3'd2 : mag[13] ? 3'd1 : 3'd0;
  always @(posedge clk) begin
    go <= 1'b0;
    if (x_stb) mem[{bank, wi}] <= xs;
    if (rst) begin
      bank <= 0; wi <= 0; tick <= 0; tick0 <= 0; cnt <= 0; blk <= 0; test_w <= test; hi_w <= hi;
    end else if (x_stb) begin
      cnt <= cnt + 1'b1; acc_or <= mag; tick <= tick + 1'b1; wi <= wi + 1'b1;
      if (wi == 0) tick0 <= tick;
      if (wi == NS - 1) begin
        wi <= 0; bank <= ~bank; go <= 1'b1; ex_q <= e; tick_q <= tick0;
        test_q <= test_w; test_w <= test; hi_q <= hi_w; hi_w <= hi; blk <= blk + 1'b1;
      end
    end
  end
  // the header, then the other bank, one sample a clock
  reg        rd, r1, r2, r3;
  reg [3:0]  hc;                         // header words to go, + 3
  reg [9:0]  ri;
  reg signed [17:0] d1, d2;
  reg signed [18:0] sh3;
  wire signed [18:0] d2x = d2;
  wire signed [18:0] rnd = (ex_q == 0) ? 19'sd0 : (19'sd1 <<< (ex_q - 3'd1));
  wire signed [18:0] sh  = (d2x + rnd) >>> ex_q;
  wire [13:0] m3 = (sh3 > 19'sd8191) ? 14'h1fff : sh3[13:0];
  reg        v4;
  reg [4:0]  fill;                       // bits waiting in acc, from its top
  reg [45:0] s4, acc;
  reg [5:0]  n4;
  wire [45:0] w = acc | s4;
  always @(posedge clk) begin
    o_valid <= 1'b0; o_first <= 1'b0; dg_start <= 1'b0;
    if (rst) begin rd <= 0; r1 <= 0; r2 <= 0; r3 <= 0; v4 <= 0; hc <= 0; fill <= 0; acc <= 0; end
    else begin
      if (go) begin hc <= 4'd12; dg_start <= 1'b1; end
      else if (hc != 0) begin
        hc <= hc - 1'b1;
        o_valid <= (hc <= 4'd9); o_first <= (hc == 4'd9);
        case (hc)
          4'd9: o_data <= 32'h31444F4B;                       // KOD1
          4'd8: o_data <= seq;
          4'd7: o_data <= {16'd1452, 16'd0};
          4'd6: o_data <= 32'h31574C48;                       // HLW1
          4'd5: o_data <= status;
          4'd4: o_data <= tick_q[31:0];
          4'd3: o_data <= {test_q, hi_q, 1'b1, ex_q, 2'b10, 8'd14, tick_q[47:32]};
          4'd2: o_data <= blk - 1'b1;
          4'd1: begin o_data <= 32'd357; rd <= 1'b1; ri <= 0; end
          default: ;
        endcase
      end
      if (rd) begin ri <= ri + 1'b1; if (ri == NS - 1) rd <= 1'b0; end
      r1 <= rd; d1 <= mem[{~bank, ri}];
      r2 <= r1; d2 <= d1;
      r3 <= r2; sh3 <= sh;
      v4 <= r3; s4 <= {m3, 32'd0} >> fill; n4 <= fill + 6'd14;
      if (r3) fill <= fill + 5'd14;                           // modulo 32
      if (v4) begin
        acc <= n4[5] ? {w[13:0], 32'd0} : w;
        if (n4[5]) begin o_valid <= 1'b1; o_data <= w[45:14]; end
      end
    end
  end
endmodule
`default_nettype wire
