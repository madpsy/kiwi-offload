// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1 ns / 1 ps
`default_nettype none

// ADC clock input -> PLL (zero-delay, feedback through BUFG) -> fabric clock.
// The PLL compensates the clock tree so ADC data captured in IOB registers
// keeps the board's source-synchronous timing (as in red-pitaya-notes).
//
// VCO must stay in 800..1600 MHz (-1 speed grade). One configuration cannot
// cover all ADC clocks the server uses, hence two builds (like the vendor's
// websdr_hf.bit / websdr_vhf.bit):
//   HF : 122.88 MHz, MULT = DIV = 8   -> VCO 983 MHz (129.6 MHz, the whole-band image: 1037 MHz)
//   VHF: 61.44 .. 110.592 MHz, MULT = DIV = 14 -> VCO 860 .. 1548 MHz
//
// A PLL that loses its lock (the ADC clock stopped or jumped) must be reset
// (UG472, "LOCKED"); it only locks by itself after configuration. So: a
// reset 64 ADC clocks after a loss (the core sees and counts it first), and
// another whenever 2^15 clocks (267 us; the PLL's longest lock time is
// 100 us) have not brought a lock. `clk` stands still while it locks, and
// bus accesses wait.

module clk_gen #(
  parameter integer CLKIN_PERIOD_PS = 8138,
  parameter integer MULT            = 8,
  parameter real    PHASE           = 0.0   // degrees the fabric clock is late (steps of 45 / MULT)
) (
  input  wire clk_p,
  input  wire clk_n,
  output wire clk,
  output wire locked,
  // the ADC clock before the PLL (the liveness bits, the PLL's reset)
  output wire clk_raw
);

  localparam real CLKIN_PERIOD = CLKIN_PERIOD_PS / 1000.0;

  wire clk_ibuf, clk_pll, fb_pll, fb_bufg;

  IBUFDS ibufds (.I(clk_p), .IB(clk_n), .O(clk_ibuf));

  (* ASYNC_REG = "TRUE" *) reg [2:0] lk = 3'b000;
  reg        was = 1'b0;                  // locked since the last reset
  reg [15:0] wait_n = 16'd0;              // clocks without a lock
  reg        pll_rst = 1'b0;
  reg [3:0]  rst_left = 4'd0;             // clocks of the reset left
  always @(posedge clk_raw) begin
    lk <= {lk[1:0], locked};
    if (pll_rst) begin
      wait_n <= 16'd0;
      was    <= 1'b0;
      rst_left <= rst_left - 4'd1;
      if (rst_left == 4'd0) pll_rst <= 1'b0;
    end else if (lk[2]) begin
      wait_n <= 16'd0;
      was    <= 1'b1;
    end else begin
      wait_n <= wait_n + 16'd1;
      if (wait_n[15] || (was && wait_n[6])) begin
        pll_rst <= 1'b1;
        rst_left <= 4'd15;
      end
    end
  end

  PLLE2_BASE #(
    .CLKIN1_PERIOD(CLKIN_PERIOD),
    .CLKFBOUT_MULT(MULT),
    .DIVCLK_DIVIDE(1),
    .CLKOUT0_DIVIDE(MULT),
    .CLKOUT0_PHASE(PHASE),
    .BANDWIDTH("OPTIMIZED")
  ) pll (
    .CLKIN1(clk_ibuf),
    .CLKFBIN(fb_bufg),
    .CLKFBOUT(fb_pll),
    .CLKOUT0(clk_pll),
    .CLKOUT1(), .CLKOUT2(), .CLKOUT3(), .CLKOUT4(), .CLKOUT5(),
    .LOCKED(locked),
    .PWRDWN(1'b0),
    .RST(pll_rst)
  );

  BUFG bufg_fb  (.I(fb_pll),  .O(fb_bufg));
  BUFG bufg_clk (.I(clk_pll), .O(clk));
  BUFG bufg_raw (.I(clk_ibuf), .O(clk_raw));

endmodule

`default_nettype wire
