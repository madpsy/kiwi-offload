// v27: receiver_stream's CmdSetWFDecim channel decode, as the eCPU drives it (wrReg2 SET_WF_CHAN, FreezeTOS,
// wrReg2 SET_WF_DECIM), for a 14-DDC image (-P tb_cfgch.N=14: ch 13 = DDC 13's cfg, ch 16 = DDC snapshots) and a
// 13-DDC one (N=13, no -DN14: ch 13 = DDC snapshots, as v25/v26). Ch 14 (raw snapshots) and every DDC's cfg are checked too.
//   iverilog -g2012 -P tb_cfgch.N=14 -DN14 -I gateware/stream -I gateware -o t gateware/stream/tb_cfgch.v \
//     gateware/stream/receiver_stream.v gateware/stream/wb_ddc.v gateware/stream/wb_fir_shared.v gateware/stream/wb_snap.v \
//     gateware/stream/wb_pack.v gateware/stream/pps_gen.v gateware/rx/iq_mixer.v gateware/stream/sim/dds_model.v \
//     gateware/support/sync_pulse.v gateware/support/sync_reg.v gateware/support/sync_wire.v && vvp -n t
`timescale 1ns / 100ps
module tb_cfgch;
    parameter N = 14;
    reg adc_clk = 0, cpu_clk = 0;
    always #7.5 adc_clk = ~adc_clk;
    always #6.0 cpu_clk = ~cpu_clk;

    reg  [31:0] tos = 0;
    reg  [10:0] op_11 = 0;
    reg         wrReg2 = 0, wrEvt2 = 0;
    wire [14:0] level = 0;
    receiver_stream #(._ADC_BITS(14), .AW(12), .MON(0), .NDDC_SET(N)) dut (
        .adc_clk(adc_clk), .adc_data(14'sd0), .adc_ovfl(1'b0),
        .rx_rd_C(), .rx_dout_C(), .wf_rd_C(), .wf_dout_C(), .wf_full_C(),
        .ticks_A(48'd0), .pps_out(), .adc_ovfl_C(), .adc_count_C(),
        .cpu_clk(cpu_clk), .rx_ser(), .wf_ser(), .tos(tos), .op_11(op_11),
        .rdReg(1'b0), .wrReg(1'b0), .wrReg2(wrReg2), .wrEvt2(wrEvt2), .wrEvtL(1'b0),
        .use_gen_C(1'b0), .self_test_en_C(1'b0), .self_test(), .debug(),
        .stream_wr_en(), .stream_wr_data(), .stream_flush(), .stream_drop(), .stream_level(level[12:0]),
        .lane_wr_en(), .lane_wr_data(), .lane_drop(), .lane_level(level[12:0])
    );

    // the eCPU's CmdSetWFDecim: rdReg HOST_RX; wrReg2 SET_REG | SET_WF_CHAN; RdReg32 HOST_RX; FreezeTOS; wrReg2 SET_REG | SET_WF_DECIM
    task wf_decim(input [15:0] ch, input [31:0] v);
        begin
            @(posedge cpu_clk); tos <= ch; op_11 <= 11'h008 | 11'd0; wrReg2 <= 1;            // SET_REG | SET_WF_CHAN
            @(posedge cpu_clk); wrReg2 <= 0; tos <= v; op_11 <= 11'h080; wrEvt2 <= 1;        // FREEZE_TOS
            @(posedge cpu_clk); wrEvt2 <= 0; op_11 <= 0;
            repeat (12) @(posedge cpu_clk);                                                  // (SYNC_REG's handshake first)
            @(posedge cpu_clk); op_11 <= 11'h008 | 11'd3; wrReg2 <= 1;                       // SET_REG | SET_WF_DECIM
            @(posedge cpu_clk); wrReg2 <= 0; op_11 <= 0;
            repeat (40) @(posedge adc_clk);
        end
    endtask

    initial begin                           // (the FPGA powers up at 0; iverilog would leave these x)
        dut.sync_set_cfg.in_level = 1'b0; dut.sync_set_cfg.sync_inst.sync = 0;
        dut.sync_latch_tos.valid_data = 1'b0; dut.sync_latch_tos.in_req = 1'b0;
        dut.sync_latch_tos.req_inst.sync = 0; dut.sync_latch_tos.ack_inst.sync = 0;
    end
    integer errs = 0, d;
    reg [31:0] v;
    reg [23:0] sd_before;
    reg [24:0] got [0:15];
    initial begin
        repeat (20) @(posedge cpu_clk);
        // every DDC's cfg (enable bit off: no stream), a distinct value each
        for (d = 0; d < N; d = d + 1) wf_decim(d, 24'h000100 + d * 24'h010101);
        // the raw snapshots (ch 14): a value only it takes
        wf_decim(14, 24'h00ab00);
        if (dut.snap_cfg !== 24'h00ab00) begin errs = errs + 1; $display("ERROR ch 14: snap_cfg %06x", dut.snap_cfg); end
        // the DDC snapshots: ch 16 on 14 DDCs, ch 13 on 13 (cfg[0] = 0: stop; nothing captured)
        sd_before = dut.sd_cfg;
        wf_decim(N > 13 ? 16 : 13, 24'h5a5a50);
        if (dut.sd_cfg !== 24'h5a5a50) begin errs = errs + 1; $display("ERROR snapshot channel %0d: sd_cfg %06x", N > 13 ? 16 : 13, dut.sd_cfg); end
        // the other channel must not reach the snapshots
        if (N > 13) begin
            wf_decim(13, 24'h000123);
            if (dut.sd_cfg !== 24'h5a5a50) begin errs = errs + 1; $display("ERROR ch 13 reached the DDC snapshots (N = 14)"); end
        end
        // read back every DDC's cfg (ch 13 rewritten above with 0x000123 on N = 14)
        got[0] = dut.ddc[0].cfg;   got[1] = dut.ddc[1].cfg;   got[2] = dut.ddc[2].cfg;   got[3] = dut.ddc[3].cfg;
        got[4] = dut.ddc[4].cfg;   got[5] = dut.ddc[5].cfg;   got[6] = dut.ddc[6].cfg;   got[7] = dut.ddc[7].cfg;
        got[8] = dut.ddc[8].cfg;   got[9] = dut.ddc[9].cfg;   got[10] = dut.ddc[10].cfg; got[11] = dut.ddc[11].cfg;
        got[12] = dut.ddc[12].cfg;
`ifdef N14
        got[13] = dut.ddc[13].cfg;
`endif
        for (d = 0; d < N; d = d + 1) begin
            v = (N > 13 && d == 13) ? 24'h000123 : 24'h000100 + d * 24'h010101;
            if (got[d] !== v[24:0]) begin errs = errs + 1; $display("ERROR ddc%0d cfg %07x, expected %07x", d, got[d], v[24:0]); end
        end
        $display("N = %0d: snapshot channel %0d, %0d DDC cfgs, ch 14: %0d errors => %s", N, N > 13 ? 16 : 13, N, errs, errs ? "FAIL" : "PASS");
        $finish;
    end
endmodule
