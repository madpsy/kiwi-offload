// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
`default_nettype none
// Real decimate-by-2 half-band FIR, the lower (hi = 0) or the upper half of the ADC's band (hi = 1: every second input
// turned over, so that half comes down inverted, and every second output, which puts it the right way up again): 16-bit samples, one per clock, to 18-bit samples (two fraction bits), one per two
// clocks. 303 taps in 38 DSP48s: each does two symmetric tap pairs, one per clock of the output period, and passes its
// sum down the DSP cascade. The centre tap (0.5) and the rounding constant enter at the cascade's top.
//   y[n] = 0.5 x[2n-151] + sum(k = 0..75) h[k] (x[2n-2k] + x[2n-302+2k])
module w8_dec2 (
  input  wire               clk,
  input  wire               rst,
  input  wire               hi,
  input  wire signed [15:0] x,
  output reg                y_stb,
  output reg  signed [17:0] y
);
  localparam integer NS = 38;
  `include "hb_coef.vh"
  (* max_fanout = 64 *) reg ph = 1'b0;                                  // 0: the first pairs' slot, 1: the second's
  reg signed [15:0] xo, xi;
  always @(posedge clk) xi <= !(hi && ph) ? x : (x == -16'sd32768) ? 16'sd32767 : -x;
  reg signed [15:0] ed [0:151];                   // even samples, the newest first
  reg signed [15:0] od [0:75];                    // the odd samples before them
  integer i;
  always @(posedge clk) begin
    ph <= rst ? 1'b0 : ~ph;
    if (!ph) xo <= xi;
    else begin                                    // ed and od hold for the two clocks after this one: ph = 0, 1
      ed[0] <= xi; od[0] <= xo;
      for (i = 1; i < 152; i = i + 1) ed[i] <= ed[i-1];
      for (i = 1; i < 76;  i = i + 1) od[i] <= od[i-1];
    end
  end
  // the cascade's top: in step with stage 0's product (three registers after its operands)
  reg signed [47:0] t0, t1, t2, t3;
  always @(posedge clk) begin
    t0 <= !ph ? ({{32{od[75][15]}}, od[75]} <<< 17) + 48'sd32768 : 48'sd0;
    t1 <= t0; t2 <= t1; t3 <= t2;
  end
  wire signed [47:0] pc [0:NS];
  assign pc[0] = t3;
  genvar j;
  generate for (j = 0; j < NS; j = j + 1) begin : st
    reg signed [15:0] a [0:j], b [0:j];
    reg [j:0] s;
    reg signed [15:0] a1, b1;
    reg signed [16:0] ad;
    reg signed [17:0] c1, c2;
    reg signed [34:0] m;
    (* use_dsp = "yes" *) reg signed [47:0] p;
    integer q;
    always @(posedge clk) begin
      a[0] <= ph ? ed[2*j+1]   : ed[2*j];
      b[0] <= ph ? ed[150-2*j] : ed[151-2*j];
      s[0] <= ph;
      for (q = 1; q <= j; q = q + 1) begin a[q] <= a[q-1]; b[q] <= b[q-1]; s[q] <= s[q-1]; end
      a1 <= a[j]; b1 <= b[j]; c1 <= s[j] ? hb_coef(2*j+1) : hb_coef(2*j);
      ad <= a1 + b1; c2 <= c1;
      m  <= ad * c2;
      p  <= pc[j] + m;
    end
    assign pc[j+1] = p;
  end endgenerate
  // the two slots' sums, then 2^18 * 16 bit -> 18 bit with two fraction bits
  reg [NS+3:0] sl;
  reg signed [47:0] first, sum;
  reg sum_v, turn = 1'b0;
  wire signed [31:0] r = sum[47:16];
  wire signed [17:0] ys = (r > 32'sd131071) ? 18'sd131071 : (r < -32'sd131071) ? -18'sd131071 : r[17:0];
  always @(posedge clk) begin
    sl <= {sl[NS+2:0], ph};
    if (!sl[NS+3]) first <= pc[NS];
    sum <= first + pc[NS]; sum_v <= sl[NS+3] && !rst;
    y_stb <= sum_v;
    if (sum_v) begin y <= (hi && turn) ? -ys : ys; turn <= ~turn; end
  end
endmodule
`default_nettype wire
