// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
`default_nettype none
// What up to N receivers share: the CIC's five combs, its output shift, and the decimate-by-2 FIR. To the bit what the
// Kiwi's WB_CIC_IQ and WB_FIR_SHARED (gateware/stream) make, for less logic: one comb pair does a receiver's sample in
// five clocks, one filter engine (P = 4) an output in eight. So sum(5 / R) over the bank's receivers must stay under 1:
// three at R = 18, or 122.88 / 10 = 12.3 MS/s in all.
module w8_bank #(parameter integer N = 4, parameter integer WC = 60, parameter integer NW = 2, parameter ACC_DSP = "yes") (   // NW: bits of a number
  input  wire               clk,
  input  wire [N-1:0]       rst, crst,         // the receivers' resets: the filter's, the comb's
  input  wire [N-1:0]       en,
  input  wire [N-1:0]       req,
  output reg  [N-1:0]       ack,
  input  wire [N*WC-1:0]    cap_i, cap_q,
  input  wire [N-1:0]       wide,              // constant: this receiver's sums have all WC bits; else five fewer
  input  wire [N*6-1:0]     shift,
  input  wire [N*4-1:0]     gain,
  output reg                c_stb = 1'b0,      // the CIC's output, for the receiver snapshots
  output reg  [NW-1:0]      c_n = 0,
  output reg  signed [23:0] c_i = 0, c_q = 0,
  output reg                o_stb = 1'b0,
  output reg  [NW-1:0]      o_n = 0,
  output reg  signed [15:0] o_i = 0, o_q = 0,
  output reg                overrun = 1'b0
);
  integer d;
  // ---- combs: x(1) = the capture, x(k+1) = x(k) - the last x(k); the last ones in LUT memory {receiver, k}
  reg [NW-1:0] pn, n = 0, n1 = 0, n2 = 0, n3 = 0, n4 = 0; reg pv;
  reg [2:0] k = 0;                             // 0 idle, 1..5
  reg signed [WC-1:0] li = 0, lq = 0, vi = 0, vq = 0;
  (* ram_style = "distributed" *) reg signed [WC-1:0] di [0:(8 << NW) - 1];
  (* ram_style = "distributed" *) reg signed [WC-1:0] dq [0:(8 << NW) - 1];
  initial for (d = 0; d < (8 << NW); d = d + 1) begin di[d] = 0; dq[d] = 0; end
  reg [2:0] mute [0:N-1]; initial for (d = 0; d < N; d = d + 1) mute[d] = 5;
  always @* begin pv = 1'b0; pn = 0; for (d = N - 1; d >= 0; d = d - 1) if (req[d] && !ack[d]) begin pv = 1'b1; pn = d; end end
  wire take = pv && (k == 0 || k == 5);
  wire signed [WC-1:0] xi = (k == 1) ? li : vi, xq = (k == 1) ? lq : vq;
  wire [NW+2:0] ca = {n, k};
  reg dn = 0;                                  // vi, vq: receiver n1's five combs done
  always @(posedge clk) begin
    ack <= 0; dn <= (k == 5) && !crst[n]; n1 <= n;
    if (take) begin ack[pn] <= 1'b1; n <= pn; li <= cap_i[pn*WC +: WC]; lq <= cap_q[pn*WC +: WC]; k <= 3'd1; end
    else k <= (k == 0 || k == 5) ? 3'd0 : k + 1'b1;
    if (k != 0) begin vi <= xi - di[ca]; vq <= xq - dq[ca]; di[ca] <= xi; dq[ca] <= xq; end
  end
  // ---- shift, I then Q: whole bytes, the rest, the limit to 24 bits
  reg signed [WC-1:0] hq = 0, s1 = 0; reg signed [23:0] s2 = 0, ih = 0; reg sg = 0, o1 = 0, o2 = 0;
  reg d1 = 0, d2 = 0, d3 = 0; reg [2:0] sf = 0;
  wire signed [WC-1:0] sn = dn ? vi : hq;
  wire [NW-1:0] ns = dn ? n1 : n2;
  // the sums wrap at their own width: the sign is taken from there, and only now, after the combs
  wire signed [WC-1:0] sm = {wide[ns] ? sn[WC-1 -: 5] : {5{sn[WC-6]}}, sn[WC-6:0]};
  wire [5:0] sh0 = shift[ns*6 +: 6] - 6'd8;
  wire signed [37:0] fine = $signed({s1[WC-1], s1[36:0]}) >>> sf;
  wire signed [23:0] lim = (o1 | o2) ? {sg, {23{!sg}}} : s2;
  always @(posedge clk) begin
    d1 <= dn; if (dn) begin hq <= vq; n2 <= n1; end
    s1 <= sm >>> {sh0[5:3], 3'b000}; sf <= sh0[2:0];
    d2 <= d1; n3 <= n2;
    s2 <= fine[23:0]; sg <= s1[WC-1];          // too big: bits above the 24 that aren't its sign
    o1 <= (s1[WC-1:30] != {(WC-30){s1[WC-1]}}); o2 <= (fine[30:23] != {8{s1[WC-1]}});
    d3 <= d2; n4 <= n3; if (d2) ih <= lim;
    c_stb <= d3 && !crst[n4]; c_n <= n4;
    if (d3) begin
      c_i <= (mute[n4] != 0) ? 24'sd0 : ih; c_q <= (mute[n4] != 0) ? 24'sd0 : lim;
      if (mute[n4] != 0) mute[n4] <= mute[n4] - 1'b1;
    end
    for (d = 0; d < N; d = d + 1) if (crst[d]) mute[d] <= 3'd5;
  end
  // ---- the delay lines: four copies, each with a read port for either end of a tap pair
  localparam integer P = 4, S = 8, AW = NW + 6;
  wire signed [17:0] coef [0:31];
  `include "wb_fir_coefs.vh"
  reg [5:0] wp [0:N-1], rb [0:N-1]; reg [N-1:0] ph = 0, rq = 0;
  initial for (d = 0; d < N; d = d + 1) begin wp[d] = 0; rb[d] = 0; end
  wire w = c_stb && en[c_n];
  wire [AW-1:0] wa = {c_n, wp[c_n]};
  reg [NW-1:0] rn; reg rv;
  always @* begin rv = 1'b0; rn = 0; for (d = N - 1; d >= 0; d = d - 1) if (rq[d]) begin rv = 1'b1; rn = d; end end
  reg busy = 0; reg [2:0] kk = 0; reg [NW-1:0] cur = 0; reg [5:0] base = 0;
  wire go = rv && (!busy || kk == S - 1);
  always @(posedge clk) begin
    overrun <= 1'b0;
    if (go) begin busy <= 1'b1; kk <= 0; cur <= rn; base <= rb[rn]; rq[rn] <= 1'b0; end
    else if (busy) begin kk <= kk + 1'b1; if (kk == S - 1) busy <= 1'b0; end
    if (w) begin
      wp[c_n] <= wp[c_n] + 1'b1; ph[c_n] <= ~ph[c_n];
      if (ph[c_n]) begin rq[c_n] <= 1'b1; rb[c_n] <= wp[c_n]; if (rq[c_n]) overrun <= 1'b1; end
    end
    for (d = 0; d < N; d = d + 1) if (rst[d]) begin ph[d] <= 1'b0; rq[d] <= 1'b0; end
  end
  // the engine: addresses, block RAM, operands (a, b, c), pre-add, product, sum of four, accumulate, round, limit
  reg [8:0] v = 0, l = 0, f = 0; reg [NW-1:0] tn [0:8];
  integer q; initial for (q = 0; q < 9; q = q + 1) tn[q] = 0;
  always @(posedge clk) begin
    v <= {v[7:0], busy}; f <= {f[7:0], kk == 0}; l <= {l[7:0], busy && kk == S - 1}; tn[0] <= cur; for (q = 1; q < 9; q = q + 1) tn[q] <= tn[q-1];
  end
  // copy g works g clocks behind copy 0, so that the products add up along the DSPs' own cascade
  wire signed [47:0] pi [0:P], pq [0:P]; assign pi[0] = 48'sd0; assign pq[0] = 48'sd0;
  wire [NW-1:0] cs [0:P-1]; wire [5:0] bs [0:P-1]; wire [2:0] ks [0:P-1];
  assign cs[0] = cur; assign bs[0] = base; assign ks[0] = kk;
  genvar g;
  generate for (g = 0; g < P; g = g + 1) begin : t
    if (g > 0) begin : dl
      reg [NW+8:0] y = 0; always @(posedge clk) y <= {cs[g-1], bs[g-1], ks[g-1]};
      assign {cs[g], bs[g], ks[g]} = y;
    end
    reg [AW-1:0] aa = 0, ab = 0; wire [47:0] ra, rb_; reg [2:0] k1 = 0;
    wire [5:0] kp = g * S + ks[g];
    always @(posedge clk) begin aa <= {cs[g], bs[g] - kp}; ab <= {cs[g], bs[g] - (6'd62 - kp)}; k1 <= ks[g]; end
    (* keep_hierarchy = "yes" *) w8_sdp #(.AW(AW)) ma (.clk(clk), .we(w), .wa(wa), .wd({c_i, c_q}), .ra(aa), .rd(ra));
    (* keep_hierarchy = "yes" *) w8_sdp #(.AW(AW)) mb (.clk(clk), .we(w), .wa(wa), .wd({c_i, c_q}), .ra(ab), .rd(rb_));
    reg signed [17:0] c0 = 0, c1 = 0; reg z = 0;
    wire [4:0] kc = g * S + k1;
    always @(posedge clk) begin c0 <= coef[kc]; c1 <= c0; z <= (g == P - 1) && (k1 == S - 1); end
    // (the centre tap, pair 31, stands alone: its second operand is cleared)
    w8_pmul mi (.clk(clk), .a(ra[47:24]), .b(rb_[47:24]), .bz(z), .c(c1), .pc(pi[g]), .p(pi[g+1]));
    w8_pmul mq (.clk(clk), .a(ra[23:0]),  .b(rb_[23:0]),  .bz(z), .c(c1), .pc(pq[g]), .p(pq[g+1]));
  end endgenerate
  // accumulate; then one rounder and limiter for I and Q in turn: (sum + 2^(s-1)) >> s, s = 26 - gain
  (* use_dsp = ACC_DSP *) reg signed [47:0] ai = 0; (* use_dsp = ACC_DSP *) reg signed [47:0] aq = 0;
  reg signed [47:0] tq = 0, r1 = 0; reg e1 = 0, e2 = 0, e3 = 0, e4 = 0; reg [NW-1:0] en1 = 0, en2 = 0, en3 = 0, en4 = 0;
  reg [3:0] g1 = 0, g2 = 0; reg signed [15:0] io = 0;
  wire [3:0] ge = e1 ? gain[en1*4 +: 4] : g1;
  wire signed [36:0] r2 = $signed(r1[47:11]) >>> (4'd15 - g2);
  wire big = (r2[36:15] != {22{r2[36]}});
  reg signed [15:0] r3 = 0;
  always @(posedge clk) begin
    ai <= (f[8] ? 48'sd0 : ai) + pi[P]; aq <= (f[8] ? 48'sd0 : aq) + pq[P];
    e1 <= v[8] && l[8]; en1 <= tn[8];                         // e1: ai, aq are whole
    if (e1) begin tq <= aq; g1 <= ge; end
    r1 <= (e1 ? ai : tq) + (48'sd1 <<< (5'd25 - ge)); g2 <= ge; e2 <= e1; en2 <= en1;
    r3 <= big ? {r2[36], {15{!r2[36]}}} : r2[15:0]; e3 <= e2; en3 <= en2;
    io <= r3; e4 <= e3 && !rst[en3]; en4 <= en3;              // r3: I, then Q
    o_stb <= e4 && !rst[en4]; o_n <= en4; o_i <= io; o_q <= r3;
  end
endmodule

// p = pc + (a + b) c in one DSP48E1: its pre-adder, all its registers and the cascade; bz: b is taken as 0
module w8_pmul (
  input  wire               clk,
  input  wire signed [23:0] a, b,
  input  wire               bz,
  input  wire signed [17:0] c,
  input  wire signed [47:0] pc,
  (* use_dsp = "yes" *) output reg signed [47:0] p = 0
);
  reg signed [23:0] ar = 0, br = 0; reg signed [24:0] s = 0; reg signed [17:0] cr = 0; (* use_dsp = "yes" *) reg signed [42:0] m = 0;
  always @(posedge clk) begin
    ar <= a; if (bz) br <= 0; else br <= b;
    s <= ar + br; cr <= c; m <= s * cr; p <= pc + m;
  end
endmodule

module w8_sdp #(parameter integer AW = 8, parameter integer DW = 48) (
  input wire clk, we, input wire [AW-1:0] wa, ra, input wire [DW-1:0] wd, output reg [DW-1:0] rd = 0);
  (* ram_style = "block" *) reg [DW-1:0] m [0:(1<<AW)-1];
  integer z; initial for (z = 0; z < (1<<AW); z = z + 1) m[z] = 0;
  always @(posedge clk) begin if (we) m[wa] <= wd; rd <= m[ra]; end
endmodule
`default_nettype wire
