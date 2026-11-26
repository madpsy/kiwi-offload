// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
`default_nettype none
// The part of a receiver that runs at the ADC's rate: oscillator, mixer, the CIC's integrators (WB_CIC_IQ's, pruned alike)
// and its decimation counter. Each decimated pair waits in cap_i, cap_q (req) for its bank's comb (w8_bank).
module w8_rx #(parameter integer LOG2_MAXR = 9, parameter integer WO = 60, parameter ACC_DSP = "yes") (
  input  wire                 clk,
  input  wire                 reset,
  input  wire signed [15:0]   adc,
  input  wire [47:0]          pinc,
  input  wire [7:0]           dither,
  input  wire [9:0]           decim,
  output reg                  rst_q = 1'b1,     // the CIC's reset, for the comb
  output reg                  req = 1'b0,
  input  wire                 ack,
  output wire signed [WO-1:0] cap_i, cap_q
);
  localparam integer W = 18 + 5 * LOG2_MAXR, P3 = 2, P4 = 5, P5 = 8;
  wire signed [17:0] mi, mq;
  w8_mix #(.ACC_DSP(ACC_DSP)) mix (.clk(clk), .pinc(pinc), .dither(dither), .x(adc), .oi(mi), .oq(mq));
  reg signed [W-1:0]    ii1 = 0, iq1 = 0, ii2 = 0, iq2 = 0;
  reg signed [W-1-P3:0] ii3 = 0, iq3 = 0;
  reg signed [W-1-P4:0] ii4 = 0, iq4 = 0;
  reg signed [W-1-P5:0] ii5 = 0, iq5 = 0, ci = 0, cq = 0;
  reg [9:0] cnt = 0;
  always @(posedge clk) begin
    ii1 <= ii1 + mi;                    iq1 <= iq1 + mq;
    ii2 <= ii2 + ii1;                   iq2 <= iq2 + iq1;
    ii3 <= ii3 + (ii2 >>> P3);          iq3 <= iq3 + (iq2 >>> P3);
    ii4 <= ii4 + (ii3 >>> (P4 - P3));   iq4 <= iq4 + (iq3 >>> (P4 - P3));
    ii5 <= ii5 + (ii4 >>> (P5 - P4));   iq5 <= iq5 + (iq4 >>> (P5 - P4));
    rst_q <= reset;
    cnt <= rst_q ? 10'd0 : (cnt >= decim - 1'b1) ? 10'd0 : cnt + 1'b1;
    if (rst_q) req <= 1'b0;
    else if (cnt == 0) begin req <= 1'b1; ci <= ii5; cq <= iq5; end
    else if (ack) req <= 1'b0;
  end
  assign cap_i = ci; assign cap_q = cq;         // sign-extended
endmodule

// Oscillator and mixer: 48-bit phase, 13 bits of it (dithered) to a quarter-wave table of 2048 x 17 bits in one block RAM
module w8_mix #(parameter ACC_DSP = "yes") (
  input  wire               clk,
  input  wire [47:0]        pinc,
  input  wire [7:0]         dither,
  input  wire signed [15:0] x,
  output reg  signed [17:0] oi = 0, oq = 0
);
  (* ram_style = "block" *) reg [16:0] rom [0:2047];
  integer i;
  initial for (i = 0; i < 2048; i = i + 1) rom[i] = $rtoi(131071.0 * $sin((i + 0.5) * 3.14159265358979323846 / 4096.0));
  (* use_dsp = ACC_DSP *) reg [47:0] acc = 0;
  reg [20:0] ph = 0; reg [10:0] as = 0, ac = 0; reg [16:0] rs = 0, rc = 0;
  reg signed [17:0] s = 0, c = 0; reg [1:0] ns = 0, nc = 0;
  reg signed [15:0] x1 = 0;
  reg signed [33:0] ms = 0, mc = 0;
  reg signed [35:0] ps = 0, pc = 0;
  always @(posedge clk) begin
    acc <= acc + pinc;
    ph  <= acc[47:27] + dither;
    as  <= ph[18:8] ^ {11{ph[19]}};  ac <= ph[18:8] ^ {11{!ph[19]}};
    ns  <= {ns[0], ph[20]};          nc <= {nc[0], ph[20] ^ ph[19]};
    rs  <= rom[as];                  rc <= rom[ac];
    s   <= {18{ns[1]}} ^ {1'b0, rs};  c  <= {18{nc[1]}} ^ {1'b0, rc};   // (the table is rounded down: v and ~v are v + 1/2, turned over)
    x1  <= x;
    ms  <= x1 * s;                   mc <= x1 * c;
    ps  <= ms + 36'sd16384;          pc <= mc + 36'sd16384;  // (rounded: 2^15 * 2^17 full scale -> 18 bits)
    oi  <= pc[32:15];                oq <= ps[32:15];
  end
endmodule
`default_nettype wire
