// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
// The Web-888's packer beside the Kiwi's: the same random samples, retunes, mantissa widths, snapshots and receiver frames.
// Prints each one's groups; check_pack.py compares them
module tb;
  localparam N = 14, AW = 10; reg clk = 0; always #4 clk = ~clk;
  integer seed, f, k, j; reg [8*80-1:0] fn;
  reg flush = 1; reg [N-1:0] reset = ~0; reg in_stb = 0; reg [3:0] in_tag = 0; reg signed [15:0] ii = 0, iq = 0;
  reg [N-1:0] net = 0, hi = 0; reg [N*24-1:0] cfg = 0; reg signed [15:0] adc = 0; reg [47:0] ticks = 0; reg [23:0] sc = 0;
  integer gap [0:N-1], per [0:N-1], hold [0:N-1]; reg [1:0] lvl = 0;
  always @(posedge clk) begin ticks <= ticks + 1; adc <= $random(seed); end
  reg [14:0] dw = 300; wire [9:0] dc = (dw + 14) / 15; reg [13:0] dh = 0; reg want = 0;
  genvar g;
  generate for (g = 0; g < 2; g = g + 1) begin : u
    wire en, ln, gr, dl, ds; wire [31:0] d; reg [15:0] nd = 0; reg [31:0] q [0:15]; reg [3:0] n = 0; integer m;
    reg req = 0, act = 0, st = 0, la = 0; reg [31:0] dd = 0; reg [14:0] c = 0; reg dn = 0;
    reg [AW:0] lev [0:1]; initial begin lev[0] = 0; lev[1] = 0; end
    if (g == 0) begin : p
      WB_PACK #(.N(N), .AW(AW), .ADC_W(16)) x (.clk(clk), .flush(flush), .reset(reset), .in_stb(in_stb), .in_tag(in_tag), .in_i(ii), .in_q(iq),
        .to_lanes(net), .cfg(cfg), .cfg_hi(hi), .adc(adc), .ticks(ticks), .aux(48'h123456789abc), .aux_tag(16'ha501), .snap_cfg(sc), .d_req(req), .d_grant(gr),
        .d_stb(st), .d_last(la), .d_abort(1'b0), .d_data(dd), .d_hdr(dh), .d_words(dw), .d_chunks(dc), .d_lanes(1'b0),
        .stream_level(lev[0]), .lane_level(lev[1]), .wr_en(en), .wr_lanes(ln), .wr_data(d), .drop_stream(ds), .drop_lanes(dl));
      initial begin #1 x.pend = 1; x.mk_pend = 1; #1 x.pend = 0; x.mk_pend = 0; end
    end else begin : p
      W8_PACK #(.N(N), .AW(AW), .ADC_W(16)) x (.clk(clk), .flush(flush), .reset(reset), .in_stb(in_stb), .in_tag(in_tag), .in_i(ii), .in_q(iq),
        .to_lanes(net), .cfg(cfg), .cfg_hi(hi), .adc(adc), .ticks(ticks), .aux(48'h123456789abc), .aux_tag(16'ha501), .snap_cfg(sc), .d_req(req), .d_grant(gr),
        .d_stb(st), .d_last(la), .d_abort(1'b0), .d_data(dd), .d_hdr(dh), .d_words(dw), .d_chunks(dc), .d_lanes(1'b0),
        .stream_level(lev[0]), .lane_level(lev[1]), .wr_en(en), .wr_lanes(ln), .wr_data(d), .drop_stream(ds), .drop_lanes(dl));
      initial begin #1 x.pend = 1; x.mk_pend = 1; #1 x.pend = 0; x.mk_pend = 0; end
    end
    always @(posedge clk) begin : o
      // a FIFO each, emptied a word in two clocks
      for (m = 0; m < 2; m = m + 1) lev[m] <= flush ? 0 : lev[m] + (en && ln == m) - (lev[m] != 0 && ticks[0]);
      if (dl) $fdisplay(f, "%0d DL %0d", g, ticks); if (ds) $fdisplay(f, "%0d DS %0d", g, ticks);
      if (flush) n <= 0; else if (en) begin
        q[n] = d; n <= n + 1; if (lev[ln] > 1020) $fdisplay(f, "%0d FULL", g);
        if (n == 15) begin $fwrite(f, "%0d G %0d", g, ln); for (m = 0; m < 16; m = m + 1) $fwrite(f, " %h", q[m]); $fwrite(f, "\n"); end
      end
      // a receiver's frame: dw samples, five clocks apart
      st <= 0; la <= 0;
      if (want && !act && !dn) req <= 1; if (!want) dn <= 0;
      if (gr) begin req <= 0; act <= 1; c <= 0; end
      if (act && ticks % 5 == 0) begin st <= 1; dd <= {dh, c, 3'd5} * 32'h9e3779b1; c <= c + 1; la <= (c == dw - 1); if (c == dw - 1) begin act <= 0; dn <= 1; end end
    end
  end endgenerate
  // the samples: a DDC's no closer than eight clocks, one a clock in all
  always @(posedge clk) begin : gen
    reg done; integer h; done = 0; in_stb <= 0;
    for (h = 0; h < N; h = h + 1) begin
      if (gap[h] > 0) gap[h] = gap[h] - 1;
      if (!done && gap[h] == 0 && !reset[h]) begin
        done = 1; in_stb <= 1; in_tag <= h; gap[h] = per[h];
        ii <= $signed($random(seed)) >>> (16 + (ticks[17:14] % 14)); iq <= $signed($random(seed)) >>> (16 + (ticks[16:13] % 14));
      end
    end
  end
  initial begin
    if (!$value$plusargs("seed=%d", seed)) seed = 1; if (!$value$plusargs("out=%s", fn)) $finish; f = $fopen(fn, "w");
    for (k = 0; k < N; k = k + 1) begin gap[k] = 0; per[k] = 60 + 20 * k; end
    repeat (20) @(posedge clk); #1 flush = 0; sc = 24'h000101;
    for (j = 0; j < 320; j = j + 1) begin
      repeat (200 + ($random(seed) & 1023)) @(posedge clk); #1;
      k = $unsigned($random(seed)) % N;                        // retune one: reset for 16 clocks, then on (or off for a while)
      reset[k] = 1; cfg[k*24 +: 24] = $random(seed); cfg[k*24 + 19 +: 3] = $unsigned($random(seed)) % 5; net[k] = $random(seed); hi[k] = $random(seed);
      per[k] = 18 + $unsigned($random(seed)) % 160;
      repeat (16) @(posedge clk); #1 reset[k] = ($unsigned($random(seed)) % 8 == 0);
      if (j % 40 == 20) begin while (u[0].p.x.s_ddc || u[1].p.x.s_ddc) @(posedge clk); #1 dw = 100 + $unsigned($random(seed)) % 1000; dh = $random(seed); want = 1; end
      if (j % 40 == 38) want = 0;
      if (j == 300) sc = 0;
    end
    repeat (4000) @(posedge clk); $fclose(f); $finish;
  end
endmodule
