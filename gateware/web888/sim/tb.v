// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
// The whole gateware with a memory behind it. +cmds=<file>: "w <address> <data>", "d <clocks>", "r <address>" in hex;
// +x=<file> the ADC's samples (hex, repeated)  +out=<file> what reaches the rings, the reference, and the reads
module clk_gen #(parameter CLKIN_PERIOD_PS = 0, MULT = 0, PHASE = 0) (input wire clk_p, clk_n, output wire clk, locked, clk_raw);
  assign clk = clk_p; assign clk_raw = clk_p; reg l = 0; assign locked = l; initial #100 l = 1;
endmodule
`ifndef NDDC
`define NDDC 12
`define NFIR 3
`define WB 0
`endif
module tb;
  reg clk = 0; always #4 clk = ~clk;
  reg [15:0] xm [0:65535]; reg [15:0] x = 0; integer xi = 0, f, c, r, i, seed = 1; reg [8*80-1:0] fn, op; reg [31:0] a, d;
  reg awv = 0, wv = 0, arv = 0; reg [31:0] awa = 0, ara = 0, wd = 0; wire awr, wr, bv, arr, rv; wire [31:0] rd;
  wire [31:0] na, la; wire nav, lav, nwv, lwv, nwl, lwl; wire [63:0] nd, ld; reg nar = 0, lar = 0, nwr = 0, lwr = 0; reg nb = 0, lb = 0;
  w8_top #(.NDDC(`NDDC), .NFIR(`NFIR), .WB(`WB)) dut (.adc_clk_p_i(clk), .adc_clk_n_i(~clk), .adc_dat_a_i(x), .adc_ofl_i(1'b0),
    .pps_i(1'b0), .ps_resetn(1'b1), .fclk(clk),
    .s_axi_awid(12'd0), .s_axi_awaddr(awa), .s_axi_awlen(4'd0), .s_axi_awsize(3'd2), .s_axi_awburst(2'd1), .s_axi_awlock(2'd0),
    .s_axi_awcache(4'd0), .s_axi_awprot(3'd0), .s_axi_awqos(4'd0), .s_axi_awvalid(awv), .s_axi_awready(awr),
    .s_axi_wid(12'd0), .s_axi_wdata(wd), .s_axi_wstrb(4'hf), .s_axi_wlast(1'b1), .s_axi_wvalid(wv), .s_axi_wready(wr),
    .s_axi_bvalid(bv), .s_axi_bready(1'b1),
    .s_axi_arid(12'd0), .s_axi_araddr(ara), .s_axi_arlen(4'd0), .s_axi_arsize(3'd2), .s_axi_arburst(2'd1), .s_axi_arlock(2'd0),
    .s_axi_arcache(4'd0), .s_axi_arprot(3'd0), .s_axi_arqos(4'd0), .s_axi_arvalid(arv), .s_axi_arready(arr), .s_axi_rready(1'b1),
    .s_axi_rvalid(rv), .s_axi_rdata(rd),
    .m_axi_awaddr(na), .m_axi_awvalid(nav), .m_axi_awready(nar), .m_axi_wdata(nd), .m_axi_wvalid(nwv), .m_axi_wlast(nwl),
    .m_axi_wready(nwr), .m_axi_bid(6'd0), .m_axi_bresp(2'd0), .m_axi_bvalid(nb), .m_axi_arready(1'b0), .m_axi_rid(6'd0),
    .m_axi_rdata(64'd0), .m_axi_rresp(2'd0), .m_axi_rlast(1'b0), .m_axi_rvalid(1'b0),
    .l_axi_awaddr(la), .l_axi_awvalid(lav), .l_axi_awready(lar), .l_axi_wdata(ld), .l_axi_wvalid(lwv), .l_axi_wlast(lwl),
    .l_axi_wready(lwr), .l_axi_bid(6'd0), .l_axi_bresp(2'd0), .l_axi_bvalid(lb), .l_axi_arready(1'b0), .l_axi_rid(6'd0),
    .l_axi_rdata(64'd0), .l_axi_rresp(2'd0), .l_axi_rlast(1'b0), .l_axi_rvalid(1'b0));
  defparam dut.framer.T_FILL = 6000;
  // the memory: ready about three clocks in four; a burst's response follows its last word
  always @(posedge clk) begin
    nar <= ($random(seed) & 3) != 0; lar <= ($random(seed) & 3) != 0; nwr <= ($random(seed) & 3) != 0; lwr <= ($random(seed) & 3) != 0;
    nb <= nwv && nwr && nwl; lb <= lwv && lwr && lwl;
    if (nav && nar) $fdisplay(f, "NA %h", na);
    if (lav && lar) $fdisplay(f, "LA %h", la);
    if (nwv && nwr) $fdisplay(f, "ND %h", nd);
    if (lwv && lwr) $fdisplay(f, "LD %h", ld);
  end
  always @(posedge clk) begin x <= {~xm[xi][15], xm[xi][14:0]}; xi <= (xi + 1) & 65535; end
  // the reference: the Kiwi's own CIC and filter on each receiver's mixer output
  genvar g;
  generate for (g = 0; g < `NDDC; g = g + 1) begin : gold
    wire s, cs; wire signed [15:0] oi, oq; wire signed [23:0] ci, cq; wire [24:0] rc = dut.ddc[g].rc;
    WB_CIC_IQ #(.BIN(18), .LOG2_MAXR((g < 4) ? 10 : 9)) cic (.clk(clk), .reset(dut.crst[g]), .decim({rc[24], rc[8:0]}), .shift(rc[14:9]),
      .in_i(dut.ddc[g].rx.mi), .in_q(dut.ddc[g].rx.mq), .out_stb(cs), .out_i(ci), .out_q(cq));
    WB_FIR #(.BIN(24), .OUTW(16)) fir (.clk(clk), .reset(dut.rsts[g]), .in_stb(cs && dut.en[g]), .in_i(ci),
      .in_q(cq), .out_gain(rc[18:15]), .out_stb(s), .out_i(oi), .out_q(oq));
    always @(posedge clk) if (s && !dut.rsts[g] && !dut.flush) $fdisplay(f, "R %0d %h%h", g, oi, oq);
    reg rq = 1; always @(posedge clk) begin rq <= dut.rsts[g]; if (rq && !dut.rsts[g]) $fdisplay(f, "RS %0d %0d", g, dut.ticks); end
  end endgenerate
`ifdef SHOWY
  always @(posedge clk) if (dut.wb.y_stb && !dut.wb.w_rst) $fdisplay(f, "Y %0d", dut.wb.y);
`endif
  // iverilog runs an always @* only when an input changes: change the packer's once, or its picks start unknown
  initial begin #1 dut.packer.pend = 1; dut.packer.mk_pend = 1; #1 dut.packer.pend = 0; dut.packer.mk_pend = 0; end
  // one oscillator's output with the ADC at full scale, for its purity
`ifdef SHOWM
  always @(posedge clk) if (dut.en[0]) $fdisplay(f, "M %0d %0d", dut.ddc[0].rx.mi, dut.ddc[0].rx.mq);
`endif
  integer t;
  initial begin
    if (!$value$plusargs("x=%s", fn)) $finish; $readmemh(fn, xm);
    if (!$value$plusargs("out=%s", fn)) $finish; f = $fopen(fn, "w");
    if (!$value$plusargs("cmds=%s", fn)) $finish; c = $fopen(fn, "r");
    repeat (1500) @(posedge clk);
    while (!$feof(c)) begin
      r = $fscanf(c, "%s %h", op, a);
      if (r == 2 && op == "d") repeat (a) @(posedge clk);
      else if (r == 2 && op == "w") begin
        r = $fscanf(c, "%h", d); #1 awa = a; wd = d; awv = 1; wv = 1;
        while (awv || wv) begin @(negedge clk); r = awr; t = wr; @(posedge clk); #1 if (r) awv = 0; if (t) wv = 0; end
        while (!bv) @(posedge clk); @(posedge clk);
      end else if (r == 2 && op == "r") begin
        #1 ara = a; arv = 1; while (!arr) @(posedge clk); @(posedge clk); #1 arv = 0;
        while (!rv) @(negedge clk); $fdisplay(f, "RD %h %h", a, rd); @(posedge clk);
      end
    end
    $fclose(f); $finish;
  end
endmodule
