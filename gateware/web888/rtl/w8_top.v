// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
`default_nettype none
// kiwi-offload on the Web-888 (Zynq 7010, 16-bit ADC at 122.88 MHz): the Kiwi's receivers, filter and packer
// (gateware/stream), and with WB = 1 also the whole-band stream. Two rings in the Zynq's memory take the data: the
// network ring holds finished datagrams (slices, or the whole band), the local ring 16-word groups for kbridge.
//
// Settings (0x40000000, read back):
//   0x00 [0] network ring runs  [1] local ring runs  [2] network ring: 0 slices, 1 whole band  [3] whole band: test
//        counter  [4] whole band: the upper half  [13:8] antenna  [14] dither  [15] PGA  [16] LED
//        (change [2] only while [0] is 0)
//   0x04 network ring: address   0x08 its length - 1 in 128-byte bursts (a multiple of 361: slices, 183: whole band)
//   0x0c local ring: address     0x10 its length - 1 in 128-byte bursts
// Commands (0x43000000, write only), as the Kiwi's CmdSetWFDecim and CmdSetRXFreq:
//   0x00 flush the packer and its FIFOs   0x04 raw ADC snapshots (WB_PACK snap_cfg)   0x08 receiver snapshots
//   (WB_SNAP_DDC cfg)   0x0c take this many datagram numbers (1 to 31, for datagrams of kbridge's own)   0x10 the next
//   number is this   0x14 copies: [14:0] these receivers' groups for the network ring go to the local ring too,
//   [15] raw snapshots' to the network ring too (a copy without room is left out; the original isn't affected)
//   0x80 + 4 n    receiver n: its configuration ([24:0]; restarts it)
//   0x100 + 8 n   receiver n: frequency, low 16 bits   0x104 + 8 n  high 32 bits (the low half first)
// Status (0x41000000, read only):
//   0x00 0x57384b4f 'W8KO'   0x04 build date   0x08 [4:0] receivers [11:8] banks [12] whole band
//   0x0c network ring: [15:0] next burst [16] runs [17] frame dropped [18] bus error [19] ADC clock locked
//   0x10 frames stored   0x14 frames dropped   0x18, 0x1c, 0x20 the same for the local ring   0x24 clock losses
//   0x28, 0x2c ADC tick, low and high (read high, low, high)   0x30 ADC overflows   0x34 PPS edges
//   0x38, 0x3c ADC tick at the last PPS edge   0x40 [15:0] groups lost before the network ring [31:16] the local ring
//   0x44 the first number taken   0x48 [15:0] filter overruns [16] receiver snapshot too fast   0x4c the ADC's largest
//   value of the last 2^20 samples
module w8_top #(
  parameter integer BUILD_ID = 0,
  parameter integer NDDC = 12,           // receivers, 5 to 14
  parameter integer NFIR = 3,            // banks (w8_bank) of up to eight; receiver n is on bank n mod NFIR
  parameter integer NACC = 14,           // receivers whose oscillator counts in a DSP48
  parameter integer WB = 0               // 1: with the whole-band stream
) (
  input  wire        adc_clk_p_i, adc_clk_n_i,
  input  wire [15:0] adc_dat_a_i,
  input  wire        adc_ofl_i,
  output wire        adc_pga_o, adc_dith_o,
  input  wire        pps_i,
  output wire [5:0]  antenna_o,
  output wire        led_o,
  input  wire        ps_resetn, fclk,
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_out CLK" *)
  (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi:m_axi:l_axi, FREQ_HZ 122880000" *)
  output wire        clk_out,
  output wire [7:0]  emio_gpio,
  input  wire [11:0] s_axi_awid,
  input  wire [31:0] s_axi_awaddr,
  input  wire [3:0]  s_axi_awlen,
  input  wire [2:0]  s_axi_awsize,
  input  wire [1:0]  s_axi_awburst,
  input  wire [1:0]  s_axi_awlock,
  input  wire [3:0]  s_axi_awcache,
  input  wire [2:0]  s_axi_awprot,
  input  wire [3:0]  s_axi_awqos,
  input  wire        s_axi_awvalid,
  input  wire [11:0] s_axi_wid,
  input  wire [31:0] s_axi_wdata,
  input  wire [3:0]  s_axi_wstrb,
  input  wire        s_axi_wlast,
  input  wire        s_axi_wvalid,
  input  wire        s_axi_bready,
  input  wire [11:0] s_axi_arid,
  input  wire [31:0] s_axi_araddr,
  input  wire [3:0]  s_axi_arlen,
  input  wire [2:0]  s_axi_arsize,
  input  wire [1:0]  s_axi_arburst,
  input  wire [1:0]  s_axi_arlock,
  input  wire [3:0]  s_axi_arcache,
  input  wire [2:0]  s_axi_arprot,
  input  wire [3:0]  s_axi_arqos,
  input  wire        s_axi_arvalid,
  input  wire        s_axi_rready,
  output wire        s_axi_awready,
  output wire        s_axi_wready,
  output wire [11:0] s_axi_bid,
  output wire [1:0]  s_axi_bresp,
  output wire        s_axi_bvalid,
  output wire        s_axi_arready,
  output wire [11:0] s_axi_rid,
  output wire [31:0] s_axi_rdata,
  output wire [1:0]  s_axi_rresp,
  output wire        s_axi_rlast,
  output wire        s_axi_rvalid,
  output wire [5:0]  m_axi_awid,
  output wire [31:0] m_axi_awaddr,
  output wire [3:0]  m_axi_awlen,
  output wire [2:0]  m_axi_awsize,
  output wire [1:0]  m_axi_awburst,
  output wire [1:0]  m_axi_awlock,
  output wire [3:0]  m_axi_awcache,
  output wire [2:0]  m_axi_awprot,
  output wire [3:0]  m_axi_awqos,
  output wire        m_axi_awvalid,
  output wire [5:0]  m_axi_wid,
  output wire [63:0] m_axi_wdata,
  output wire [7:0]  m_axi_wstrb,
  output wire        m_axi_wlast,
  output wire        m_axi_wvalid,
  output wire        m_axi_bready,
  output wire [5:0]  m_axi_arid,
  output wire [31:0] m_axi_araddr,
  output wire [3:0]  m_axi_arlen,
  output wire [2:0]  m_axi_arsize,
  output wire [1:0]  m_axi_arburst,
  output wire [1:0]  m_axi_arlock,
  output wire [3:0]  m_axi_arcache,
  output wire [2:0]  m_axi_arprot,
  output wire [3:0]  m_axi_arqos,
  output wire        m_axi_arvalid,
  output wire        m_axi_rready,
  input  wire        m_axi_awready,
  input  wire        m_axi_wready,
  input  wire [5:0]  m_axi_bid,
  input  wire [1:0]  m_axi_bresp,
  input  wire        m_axi_bvalid,
  input  wire        m_axi_arready,
  input  wire [5:0]  m_axi_rid,
  input  wire [63:0] m_axi_rdata,
  input  wire [1:0]  m_axi_rresp,
  input  wire        m_axi_rlast,
  input  wire        m_axi_rvalid,
  output wire [5:0]  l_axi_awid,
  output wire [31:0] l_axi_awaddr,
  output wire [3:0]  l_axi_awlen,
  output wire [2:0]  l_axi_awsize,
  output wire [1:0]  l_axi_awburst,
  output wire [1:0]  l_axi_awlock,
  output wire [3:0]  l_axi_awcache,
  output wire [2:0]  l_axi_awprot,
  output wire [3:0]  l_axi_awqos,
  output wire        l_axi_awvalid,
  output wire [5:0]  l_axi_wid,
  output wire [63:0] l_axi_wdata,
  output wire [7:0]  l_axi_wstrb,
  output wire        l_axi_wlast,
  output wire        l_axi_wvalid,
  output wire        l_axi_bready,
  output wire [5:0]  l_axi_arid,
  output wire [31:0] l_axi_araddr,
  output wire [3:0]  l_axi_arlen,
  output wire [2:0]  l_axi_arsize,
  output wire [1:0]  l_axi_arburst,
  output wire [1:0]  l_axi_arlock,
  output wire [3:0]  l_axi_arcache,
  output wire [2:0]  l_axi_arprot,
  output wire [3:0]  l_axi_arqos,
  output wire        l_axi_arvalid,
  output wire        l_axi_rready,
  input  wire        l_axi_awready,
  input  wire        l_axi_wready,
  input  wire [5:0]  l_axi_bid,
  input  wire [1:0]  l_axi_bresp,
  input  wire        l_axi_bvalid,
  input  wire        l_axi_arready,
  input  wire [5:0]  l_axi_rid,
  input  wire [63:0] l_axi_rdata,
  input  wire [1:0]  l_axi_rresp,
  input  wire        l_axi_rlast,
  input  wire        l_axi_rvalid
);
  wire clk, pll_locked, clk_raw;
  // the whole-band image runs at 129.6 MHz, the other at 122.88. At 129.6 the ADC's data (valid 4.0 ns after its clock at the
  // latest, 1.3 at the earliest) leaves the input registers little setup and plenty of hold: they clock 0.48 ns later there
  clk_gen #(.CLKIN_PERIOD_PS(WB ? 7716 : 8138), .MULT(8), .PHASE(WB ? 22.5 : 0.0)) clkgen (.clk_p(adc_clk_p_i), .clk_n(adc_clk_n_i), .clk(clk),
    .locked(pll_locked), .clk_raw(clk_raw));
  assign clk_out = clk;
  // rst: once, after the first lock (never again: a cut bus transaction would hang the CPU); rst_dp: the data path
  (* ASYNC_REG = "TRUE" *) reg [3:0] lk = 4'hf;
  reg [7:0] por = 8'd0; reg rst = 1'b1, rst_dp = 1'b1, unl_d = 1'b1; reg [31:0] unlocks = 0;
  always @(posedge clk) begin
    lk <= {lk[2:0], !pll_locked};
    if (!lk[3] && !por[7]) por <= por + 1'b1;
    rst <= !por[7]; rst_dp <= !por[7] || lk[3];
    unl_d <= lk[3]; if (!rst && lk[3] && !unl_d) unlocks <= unlocks + 1'b1;
  end
  (* IOB = "TRUE" *) reg [15:0] adc_iob = 0;
  (* IOB = "TRUE" *) reg ofl_iob = 0;
  reg signed [15:0] adc = 0; reg ovf = 0;
  always @(posedge clk) begin
    adc_iob <= adc_dat_a_i; ofl_iob <= adc_ofl_i;
    adc <= {~adc_iob[15], adc_iob[14:0]}; ovf <= ofl_iob;
  end

  // ---- registers
  wire [5*32-1:0] cfg; wire [20*32-1:0] sts;
  wire ev_v; wire [9:0] ev_i; wire [31:0] ev_d;
  axi_regs #(.CFG_WORDS(5), .STS_WORDS(20)) regs (.clk(clk), .rst(rst), .cfg(cfg), .sts(sts),
    .pps_data(32'd0), .pps_valid(1'b0), .pps_pop(), .ev_valid(ev_v), .ev_idx(ev_i), .ev_data(ev_d),
    .s_axi_awid(s_axi_awid),
    .s_axi_awaddr(s_axi_awaddr),
    .s_axi_awlen(s_axi_awlen),
    .s_axi_awsize(s_axi_awsize),
    .s_axi_awburst(s_axi_awburst),
    .s_axi_awlock(s_axi_awlock),
    .s_axi_awcache(s_axi_awcache),
    .s_axi_awprot(s_axi_awprot),
    .s_axi_awqos(s_axi_awqos),
    .s_axi_awvalid(s_axi_awvalid),
    .s_axi_wid(s_axi_wid),
    .s_axi_wdata(s_axi_wdata),
    .s_axi_wstrb(s_axi_wstrb),
    .s_axi_wlast(s_axi_wlast),
    .s_axi_wvalid(s_axi_wvalid),
    .s_axi_bready(s_axi_bready),
    .s_axi_arid(s_axi_arid),
    .s_axi_araddr(s_axi_araddr),
    .s_axi_arlen(s_axi_arlen),
    .s_axi_arsize(s_axi_arsize),
    .s_axi_arburst(s_axi_arburst),
    .s_axi_arlock(s_axi_arlock),
    .s_axi_arcache(s_axi_arcache),
    .s_axi_arprot(s_axi_arprot),
    .s_axi_arqos(s_axi_arqos),
    .s_axi_arvalid(s_axi_arvalid),
    .s_axi_rready(s_axi_rready),
    .s_axi_awready(s_axi_awready),
    .s_axi_wready(s_axi_wready),
    .s_axi_bid(s_axi_bid),
    .s_axi_bresp(s_axi_bresp),
    .s_axi_bvalid(s_axi_bvalid),
    .s_axi_arready(s_axi_arready),
    .s_axi_rid(s_axi_rid),
    .s_axi_rdata(s_axi_rdata),
    .s_axi_rresp(s_axi_rresp),
    .s_axi_rlast(s_axi_rlast),
    .s_axi_rvalid(s_axi_rvalid));
  wire net_en = cfg[0], loc_en = cfg[1], net_wb = cfg[2] && (WB != 0);
  assign antenna_o = cfg[13:8]; assign adc_dith_o = cfg[14]; assign adc_pga_o = cfg[15]; assign led_o = cfg[16];

  reg        c_v = 1'b0; reg [9:0] c_i = 0; reg [31:0] c_d_ = 0;
  reg        flush = 1'b1, sd_stb = 1'b0, take = 1'b0, seq_set = 1'b0;
  reg [23:0] snap_cfg = 0, sd_cfg = 0; reg [15:0] also = 0; reg [4:0] tk_n = 0;
  always @(posedge clk) begin
    c_v <= ev_v; c_i <= ev_i; c_d_ <= ev_d;
    flush <= rst_dp || (c_v && c_i == 0);
    sd_stb <= c_v && c_i == 2; take <= c_v && c_i == 3; seq_set <= c_v && c_i == 4;
    if (c_v && c_i == 1) snap_cfg <= c_d_[23:0];
    if (c_v && c_i == 2) sd_cfg <= c_d_[23:0];
    if (c_v && c_i == 3) tk_n <= c_d_[4:0];
    if (c_v && c_i == 5) also <= c_d_[15:0];
  end

  // ---- time
  reg [47:0] ticks = 0, pps_at = 0; reg [31:0] ovfs = 0, ppsn = 0;
  (* ASYNC_REG = "TRUE" *) reg [2:0] pp = 0;
  always @(posedge clk) begin
    ticks <= ticks + 1'b1; pp <= {pp[1:0], pps_i};
    if (ovf) ovfs <= ovfs + 1'b1;
    if (pp[1] && !pp[2]) begin ppsn <= ppsn + 1'b1; pps_at <= ticks; end
  end
  // the ADC's level
  reg [14:0] mag = 0, pk = 0, pk_q = 0; reg [19:0] pkn = 0;
  always @(posedge clk) begin
    mag <= adc[15] ? ~adc[14:0] : adc[14:0]; pkn <= pkn + 1'b1;
    if (&pkn) begin pk_q <= (mag > pk) ? mag : pk; pk <= 0; end else if (mag > pk) pk <= mag;
  end

  // ---- datagram numbers: one sequence for the network ring's datagrams and kbridge's own
  reg [31:0] seq = 0, seq_dg = 0, seq_tk = 0; reg tk_p = 0;
  wire dg_s, dg_w; wire dg = dg_s | dg_w;
  always @(posedge clk) begin
    tk_p <= (tk_p && dg) || take;
    if (seq_set) seq <= c_d_; else if (dg || tk_p) seq <= seq + (dg ? 5'd1 : tk_n);
    if (dg) seq_dg <= seq; else if (tk_p) seq_tk <= seq;
  end

  // ---- receivers: receiver g is number g / NFIR of bank g mod NFIR
  localparam integer SNAPN = 4, SNAP0 = NDDC - SNAPN, WC = 60, NE = (NDDC + NFIR - 1) / NFIR, NW = (NE > 4) ? 3 : 2;    // NE: a bank's
  wire [NDDC-1:0]    rsts, crst, to_net, cfg_hi, req; reg [NDDC-1:0] en = 0;
  wire [NDDC*24-1:0] cfgs;
  wire [NDDC*WC-1:0] capi, capq;
  wire [NFIR-1:0]    b_stb, c_stb, fovr; wire [NFIR*NW-1:0] b_n, c_n; wire [NFIR*32-1:0] b_d; wire [NFIR*48-1:0] c_d;
  wire [NFIR*NE-1:0] ack;
  wire [SNAPN-1:0]   sd_own; wire sd_hold;
  // the oscillators' dither: eight new bits a clock (x^31 + x^28 + 1)
  reg [30:0] lfsr = 31'h2aaa1234; reg [7:0] dith = 0;
  always @(posedge clk) begin lfsr <= {lfsr[22:0], lfsr[30:23] ^ lfsr[27:20]}; dith <= lfsr[7:0]; end
  genvar g, k;
  generate for (g = 0; g < NDDC; g = g + 1) begin : ddc
    reg [47:0] pinc = 0; reg [15:0] pinc_l = 0; reg [24:0] rc = 0; reg [3:0] rst_cnt = 4'hf; reg rst_q = 1'b1;
    always @(posedge clk) begin
      if (c_v && c_i == 64 + 2*g) pinc_l <= c_d_[15:0];
      if (c_v && c_i == 65 + 2*g) pinc <= {c_d_, pinc_l};
      if (c_v && c_i == 32 + g) begin rc <= c_d_[24:0]; rst_cnt <= 4'hf; end
      else if (rst_cnt != 0) rst_cnt <= rst_cnt - 1'b1;
      en[g] <= rc[22] && (rst_cnt == 0);
      rst_q <= (rst_cnt != 0) || !rc[22];
    end
    assign rsts[g] = rst_q;
    assign to_net[g] = rc[23];
    assign cfgs[g*24 +: 24] = {1'b0, rc[22:0]};              // (the ring is no business of the clients')
    assign cfg_hi[g] = rc[24];
    wire hold = (g >= SNAP0 && sd_own[(g >= SNAP0) ? g - SNAP0 : 0]) ? sd_hold : rst_q;
    reg signed [15:0] adc_g = 0;                              // (a copy each: the ADC's bits reach every receiver)
    always @(posedge clk) adc_g <= adc;
    w8_rx #(.LOG2_MAXR((g < 4) ? 10 : 9), .WO(WC), .ACC_DSP((g < NACC) ? "yes" : "no")) rx (.clk(clk), .reset(hold), .adc(adc_g),
      .pinc(pinc), .dither(dith), .decim({rc[24], rc[8:0]}), .rst_q(crst[g]), .req(req[g]), .ack(ack[(g%NFIR)*NE + g/NFIR]),
      .cap_i(capi[g*WC +: WC]), .cap_q(capq[g*WC +: WC]));
  end endgenerate
  generate for (k = 0; k < NFIR; k = k + 1) begin : bk
    wire [NE-1:0] rs, cr, eb, rq, wd; wire [NE*WC-1:0] ii, iq; wire [NE*4-1:0] gn; wire [NE*6-1:0] sh;
    for (g = 0; g < NE; g = g + 1) begin : in
      if (g * NFIR + k < NDDC) begin : u
        localparam integer M = g * NFIR + k;
        assign wd[g] = (M < 4);
        assign rs[g] = rsts[M]; assign cr[g] = crst[M]; assign eb[g] = en[M]; assign rq[g] = req[M];
        assign ii[g*WC +: WC] = capi[M*WC +: WC]; assign iq[g*WC +: WC] = capq[M*WC +: WC];
        assign gn[g*4 +: 4] = cfgs[M*24 + 15 +: 4]; assign sh[g*6 +: 6] = cfgs[M*24 + 9 +: 6];
      end else begin : n
        assign wd[g] = 1'b0; assign rs[g] = 1'b1; assign cr[g] = 1'b1; assign eb[g] = 1'b0; assign rq[g] = 1'b0;
        assign ii[g*WC +: WC] = 0; assign iq[g*WC +: WC] = 0; assign gn[g*4 +: 4] = 0; assign sh[g*6 +: 6] = 0;
      end
    end
    w8_bank #(.N(NE), .WC(WC), .NW(NW), .ACC_DSP((WB != 0) ? "no" : "yes")) bank (.clk(clk), .rst(rs), .crst(cr), .en(eb), .req(rq), .ack(ack[k*NE +: NE]), .cap_i(ii),
      .cap_q(iq), .wide(wd), .shift(sh), .gain(gn), .c_stb(c_stb[k]), .c_n(c_n[k*NW +: NW]), .c_i(c_d[k*48+24 +: 24]), .c_q(c_d[k*48 +: 24]),
      .o_stb(b_stb[k]), .o_n(b_n[k*NW +: NW]), .o_i(b_d[k*32+16 +: 16]), .o_q(b_d[k*32 +: 16]), .overrun(fovr[k]));
  end endgenerate
  // the banks' outputs, one at a time, to the packer
  reg [NFIR-1:0] hv = 0; reg [NFIR*36-1:0] hd = 0;
  reg ps = 0; reg [35:0] pd = 0; reg [NFIR-1:0] sel; reg [35:0] seld; integer m;
  always @* begin
    sel = 0; seld = 0;
    for (m = NFIR - 1; m >= 0; m = m - 1) if (hv[m]) begin sel = 0; sel[m] = 1'b1; seld = hd[m*36 +: 36]; end
  end
  reg [3:0] tg;
  always @(posedge clk) begin
    hv <= (hv & ~sel) | b_stb; ps <= |hv; pd <= seld;
    for (m = 0; m < NFIR; m = m + 1) begin tg = b_n[m*NW +: NW] * NFIR + m; if (b_stb[m]) hd[m*36 +: 36] <= {tg, b_d[m*32 +: 32]}; end
  end
  // the borrowed receiver's CIC output, for the receiver snapshots: one register, its strobe by number
  reg [SNAPN-1:0] sc_stb = 0, sc_now; reg [47:0] sc_d = 0, sc_sel; integer u;
  always @* begin
    sc_now = 0; sc_sel = 0;
    for (m = 0; m < NFIR; m = m + 1) for (u = 0; u < SNAPN; u = u + 1)
      if ((SNAP0 + u) % NFIR == m && c_stb[m] && c_n[m*NW +: NW] == (SNAP0 + u) / NFIR && sd_own[u]) begin
        sc_now[u] = 1'b1; sc_sel = sc_sel | c_d[m*48 +: 48];
      end
  end
  always @(posedge clk) begin sc_stb <= sc_now; if (|sc_now) sc_d <= sc_sel; end

  // ---- receiver snapshots and the packer
  wire sd_req, sd_grant, sd_dstb, sd_last, sd_abort, sd_lanes, sd_ovr;
  wire [31:0] sd_data; wire [13:0] sd_hdr; wire [14:0] sd_words; wire [9:0] sd_chunks; wire [SNAPN-1:0] sd_busy;
  generate for (g = 0; g < SNAPN; g = g + 1) begin : sdb assign sd_busy[g] = cfgs[(SNAP0 + g)*24 + 22]; end endgenerate
  WB_SNAP_DDC #(.NS(SNAPN)) snapddc (.clk(clk), .flush(flush), .cfg_stb(sd_stb), .cfg(sd_cfg), .src_busy(sd_busy),
    .in_stb(sc_stb), .in_i({SNAPN{sc_d[47:24]}}), .in_q({SNAPN{sc_d[23:0]}}),
    .own(sd_own), .cic_hold(sd_hold), .d_req(sd_req), .d_grant(sd_grant), .d_stb(sd_dstb), .d_last(sd_last),
    .d_data(sd_data), .d_abort(sd_abort), .d_hdr(sd_hdr), .d_words(sd_words), .d_chunks(sd_chunks), .d_lanes(sd_lanes),
    .ovr(sd_ovr));
  localparam integer AW = 10;
  wire pk_en, pk_net, pk_dl, pk_dn; wire [31:0] pk_data; wire [AW:0] n_cnt, l_cnt;
  W8_PACK #(.N(NDDC), .AW(AW), .ADC_W(16)) packer (.clk(clk), .flush(flush), .reset(rsts),
    .in_stb(ps), .in_tag(pd[35:32]), .in_i(pd[31:16]), .in_q(pd[15:0]), .to_lanes(to_net), .cfg(cfgs), .cfg_hi(cfg_hi),
    .adc(adc), .ticks(ticks), .aux(48'd0), .aux_tag(16'd0), .snap_cfg(snap_cfg),
    .d_req(sd_req), .d_grant(sd_grant), .d_stb(sd_dstb), .d_last(sd_last), .d_abort(sd_abort), .d_data(sd_data),
    .d_hdr(sd_hdr), .d_words(sd_words), .d_chunks(sd_chunks), .d_lanes(sd_lanes),
    .stream_level(l_cnt), .lane_level(n_cnt), .wr_en(pk_en), .wr_lanes(pk_net), .wr_data(pk_data),
    .drop_stream(pk_dl), .drop_lanes(pk_dn));
  reg [15:0] lost_n = 0, lost_l = 0, over = 0;
  always @(posedge clk) begin
    if (pk_dn) lost_n <= lost_n + 1'b1;
    if (pk_dl) lost_l <= lost_l + 1'b1;
    if (|fovr) over <= over + 1'b1;
  end

  // a group's words follow each other: its first says whose it is. The network FIFO opens and closes between groups
  reg [3:0] pn = 0; reg cp = 0, n_open = 0, n_rm = 0, l_rm = 0; wire n_run;
  wire ptag15 = &pk_data[31:28];
  wire cp_now = (pn != 0) ? cp : pk_net ? (!ptag15 && also[pk_data[31:28]] && l_rm) : (ptag15 && pk_data[27:24] == 1 && also[15] && n_rm);
  always @(posedge clk) begin
    n_rm <= (n_cnt <= (1 << AW) - 32); l_rm <= (l_cnt <= (1 << AW) - 32);
    if (flush) pn <= 0; else if (pk_en) begin pn <= pn + 1'b1; cp <= cp_now; end
    if (flush || (pk_en ? pn == 15 : pn == 0)) n_open <= n_run && !net_wb;
  end

  // ---- the network ring
  wire n_room, n_ovf, n_err; wire [15:0] n_ptr; wire [31:0] n_frames, n_drops;
  wire [31:0] nf_d; wire nf_v, nf_r;
  sync_fifo #(.W(32), .AW(AW), .STYLE("block")) nfifo (.clk(clk), .rst(flush || !n_open), .wdata(pk_data), .wvalid(pk_en && (pk_net || cp_now)),
    .full(), .rdata(nf_d), .rvalid(nf_v), .rready(nf_r), .count(n_cnt));
  wire fr_v, fr_f; wire [31:0] fr_d;
  w8_framer #(.NCH(NDDC)) framer (.clk(clk), .rst(flush || !n_run || net_wb), .room(n_room), .f_data(nf_d), .f_valid(nf_v),
    .f_count(n_cnt), .f_ready(nf_r), .dg_start(dg_s), .seq(seq_dg), .o_valid(fr_v), .o_first(fr_f), .o_data(fr_d));
  wire hw_v, hw_f; wire [31:0] hw_d;
  generate if (WB != 0) begin : wb
    wire y_stb; wire signed [17:0] y; reg hi = 0, w_rst = 1; reg [15:0] clips = 0; reg [10:0] wpk = 0; reg [31:0] wst = 0;
    always @(posedge clk) begin
      hi <= cfg[4]; w_rst <= rst_dp || !n_run || !net_wb;
      if (ovf) clips <= clips + 1'b1;
      if (dg_w) begin wst <= {clips, 5'd0, wpk}; wpk <= mag[14:4]; end else if (mag[14:4] > wpk) wpk <= mag[14:4];
    end
    w8_dec2 dec (.clk(clk), .rst(rst_dp), .hi(hi), .x(adc), .y_stb(y_stb), .y(y));
    w8_hlw1 hlw (.clk(clk), .rst(w_rst), .test(cfg[3]), .hi(hi), .x_stb(y_stb), .x(y), .status(wst),
      .dg_start(dg_w), .seq(seq_dg), .o_valid(hw_v), .o_first(hw_f), .o_data(hw_d));
  end else begin : no_wb
    assign dg_w = 1'b0; assign hw_v = 1'b0; assign hw_f = 1'b0; assign hw_d = 32'd0;
  end endgenerate
  wire ng_v, ng_f; wire [63:0] ng_d;
  w8_gear ngear (.clk(clk), .rst(!n_run), .i_valid(net_wb ? hw_v : fr_v), .i_first(net_wb ? hw_f : fr_f),
    .i_data(net_wb ? hw_d : fr_d), .o_valid(ng_v), .o_first(ng_f), .o_data(ng_d));
  axi_ring_writer #(.FIFO_AW(10), .FRAME(361), .VARLEN(1), .ID_W(6), .FIFO_STYLE("block")) ndma (.clk(clk), .rst(rst),
    .enable(net_en), .base_addr(cfg[1*32 +: 32]), .len_m1(cfg[2*32 +: 16]), .oneshot(16'd0), .running(n_run), .room(n_room),
    .ptr(n_ptr), .burst_done(), .overflow(n_ovf), .frames(n_frames), .drops(n_drops), .bursts(), .bresp_err(n_err),
    .s_data(ng_d), .s_valid(ng_v), .s_first(ng_f),
    .m_axi_awid(m_axi_awid),
    .m_axi_awaddr(m_axi_awaddr),
    .m_axi_awlen(m_axi_awlen),
    .m_axi_awsize(m_axi_awsize),
    .m_axi_awburst(m_axi_awburst),
    .m_axi_awlock(m_axi_awlock),
    .m_axi_awcache(m_axi_awcache),
    .m_axi_awprot(m_axi_awprot),
    .m_axi_awqos(m_axi_awqos),
    .m_axi_awvalid(m_axi_awvalid),
    .m_axi_wid(m_axi_wid),
    .m_axi_wdata(m_axi_wdata),
    .m_axi_wstrb(m_axi_wstrb),
    .m_axi_wlast(m_axi_wlast),
    .m_axi_wvalid(m_axi_wvalid),
    .m_axi_bready(m_axi_bready),
    .m_axi_arid(m_axi_arid),
    .m_axi_araddr(m_axi_araddr),
    .m_axi_arlen(m_axi_arlen),
    .m_axi_arsize(m_axi_arsize),
    .m_axi_arburst(m_axi_arburst),
    .m_axi_arlock(m_axi_arlock),
    .m_axi_arcache(m_axi_arcache),
    .m_axi_arprot(m_axi_arprot),
    .m_axi_arqos(m_axi_arqos),
    .m_axi_arvalid(m_axi_arvalid),
    .m_axi_rready(m_axi_rready),
    .m_axi_awready(m_axi_awready),
    .m_axi_wready(m_axi_wready),
    .m_axi_bid(m_axi_bid),
    .m_axi_bresp(m_axi_bresp),
    .m_axi_bvalid(m_axi_bvalid),
    .m_axi_arready(m_axi_arready),
    .m_axi_rid(m_axi_rid),
    .m_axi_rdata(m_axi_rdata),
    .m_axi_rresp(m_axi_rresp),
    .m_axi_rlast(m_axi_rlast),
    .m_axi_rvalid(m_axi_rvalid));

  // ---- the local ring
  wire l_run, l_room, l_ovf, l_err; wire [15:0] l_ptr; wire [31:0] l_frames, l_drops;
  wire [31:0] lf_d; wire lf_v; reg l_go = 0; reg [4:0] l_n = 0; reg lg_iv = 0, lg_if = 0; reg [31:0] lg_id = 0;
  sync_fifo #(.W(32), .AW(AW), .STYLE("block")) lfifo (.clk(clk), .rst(flush), .wdata(pk_data), .wvalid(pk_en && (!pk_net || cp_now)),
    .full(), .rdata(lf_d), .rvalid(lf_v), .rready(l_go), .count(l_cnt));
  // the ring shows whole bursts, two groups each: an odd group (a snapshot's last) is followed by a fill group once
  // nothing has come for 2^13 clocks, so that it doesn't wait for the next snapshot
  reg l_fl = 0, l_odd = 0; reg [12:0] l_idle = 0;
  always @(posedge clk) begin
    lg_iv <= l_go | l_fl; lg_if <= (l_go | l_fl) && (l_n == 0); lg_id <= !l_fl ? lf_d : (l_n == 0) ? 32'hF1FFFFFF : 32'd0;
    l_idle <= (l_go || l_fl || l_n != 0 || l_cnt != 0 || !l_odd) ? 13'd0 : l_idle + {12'd0, !(&l_idle)};
    if (flush || !l_run) begin l_go <= 0; l_fl <= 0; l_odd <= 0; l_n <= 0; end
    else begin
      if ((l_go || l_fl) && l_n == 0) l_odd <= !l_odd;
      l_n <= (l_go || l_fl || l_n != 0) ? l_n + 1'b1 : 5'd0;         // 16 words, then 16 clocks for the counts to settle
      if (l_go || l_fl) begin l_go <= l_go && (l_n != 15); l_fl <= l_fl && (l_n != 15); end
      else if (l_n == 0 && l_cnt >= 16 && l_room) l_go <= 1'b1;
      else if (l_n == 0 && l_cnt == 0 && l_odd && (&l_idle) && l_room) l_fl <= 1'b1;
    end
  end
  wire lg_v, lg_f; wire [63:0] lg_d;
  w8_gear lgear (.clk(clk), .rst(!l_run), .i_valid(lg_iv), .i_first(lg_if), .i_data(lg_id), .o_valid(lg_v), .o_first(lg_f), .o_data(lg_d));
  axi_ring_writer #(.FIFO_AW(9), .FRAME(8), .VARLEN(1), .ID_W(6), .FIFO_STYLE("block")) ldma (.clk(clk), .rst(rst),
    .enable(loc_en), .base_addr(cfg[3*32 +: 32]), .len_m1(cfg[4*32 +: 16]), .oneshot(16'd0), .running(l_run), .room(l_room),
    .ptr(l_ptr), .burst_done(), .overflow(l_ovf), .frames(l_frames), .drops(l_drops), .bursts(), .bresp_err(l_err),
    .s_data(lg_d), .s_valid(lg_v), .s_first(lg_f),
    .m_axi_awid(l_axi_awid),
    .m_axi_awaddr(l_axi_awaddr),
    .m_axi_awlen(l_axi_awlen),
    .m_axi_awsize(l_axi_awsize),
    .m_axi_awburst(l_axi_awburst),
    .m_axi_awlock(l_axi_awlock),
    .m_axi_awcache(l_axi_awcache),
    .m_axi_awprot(l_axi_awprot),
    .m_axi_awqos(l_axi_awqos),
    .m_axi_awvalid(l_axi_awvalid),
    .m_axi_wid(l_axi_wid),
    .m_axi_wdata(l_axi_wdata),
    .m_axi_wstrb(l_axi_wstrb),
    .m_axi_wlast(l_axi_wlast),
    .m_axi_wvalid(l_axi_wvalid),
    .m_axi_bready(l_axi_bready),
    .m_axi_arid(l_axi_arid),
    .m_axi_araddr(l_axi_araddr),
    .m_axi_arlen(l_axi_arlen),
    .m_axi_arsize(l_axi_arsize),
    .m_axi_arburst(l_axi_arburst),
    .m_axi_arlock(l_axi_arlock),
    .m_axi_arcache(l_axi_arcache),
    .m_axi_arprot(l_axi_arprot),
    .m_axi_arqos(l_axi_arqos),
    .m_axi_arvalid(l_axi_arvalid),
    .m_axi_rready(l_axi_rready),
    .m_axi_awready(l_axi_awready),
    .m_axi_wready(l_axi_wready),
    .m_axi_bid(l_axi_bid),
    .m_axi_bresp(l_axi_bresp),
    .m_axi_bvalid(l_axi_bvalid),
    .m_axi_arready(l_axi_arready),
    .m_axi_rid(l_axi_rid),
    .m_axi_rdata(l_axi_rdata),
    .m_axi_rresp(l_axi_rresp),
    .m_axi_rlast(l_axi_rlast),
    .m_axi_rvalid(l_axi_rvalid));

  wire [3:0] nfir4 = NFIR; wire [4:0] nddc5 = NDDC; wire wb1 = (WB != 0);
  assign sts = {{17'd0, pk_q}, {15'd0, sd_ovr, over}, seq_tk, {lost_l, lost_n}, {16'd0, pps_at[47:32]}, pps_at[31:0], ppsn, ovfs,
    {16'd0, ticks[47:32]}, ticks[31:0], unlocks, l_drops, l_frames, {13'd0, l_err, l_ovf, l_run, l_ptr}, n_drops, n_frames,
    {12'd0, !lk[3], n_err, n_ovf, n_run, n_ptr}, {19'd0, wb1, nfir4, 3'd0, nddc5}, BUILD_ID[31:0], 32'h57384b4f};
  // liveness bits, readable from the PS without touching the PL (as web888-ng-hw)
  reg [26:0] hb_clk = 0, hb_adc = 0; reg [25:0] hb_f = 0;
  always @(posedge clk) hb_clk <= hb_clk + 1'b1;
  always @(posedge clk_raw) hb_adc <= hb_adc + 1'b1;
  always @(posedge fclk) hb_f <= hb_f + 1'b1;
  assign emio_gpio = {1'b0, hb_f[25], hb_adc[26], ps_resetn, rst, hb_clk[26], pll_locked, pps_i};
endmodule
`default_nettype wire
