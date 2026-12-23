// The four TMDS pairs of connector J7 (clock, data 0..2) sampled at 2.4 GS/s: each pair goes into an
// IBUFDS_DIFF_OUT (TMDS_33); its true output through an IDELAYE2 at tap 0 and its inverted output through an
// IDELAYE2 of NTAP taps (78 ps each with the 200 MHz reference: 5 taps = 0.39 ns, about half of the 0.83 ns between
// two edges of the 600 MHz sample clock) into an ISERDESE2 each, DDR 1:8 on 600 MHz (Q8 holds the oldest sample, as
// in tmds_sampler). The delayed path samples the input 0.39 ns earlier than the other at the same clock edge, so
// the two interleave: q[2k] = true sample k, q[2k+1] = the inverted path's sample k, inverted back (k = 0 newest,
// bit 15 the oldest). Sixteen samples per 150 MHz cycle per pair, spaced 0.39 / 0.44 ns. The second ISERDES sits in
// the N pin's input logic (the dual-sampling arrangement of Xilinx XAPP1017). p_* are the true samples alone
// (1.2 GS/s, as tmds_sampler gives them) for an ILA. The ISERDESes stay in reset until the MMCM is locked and the
// IDELAYCTRL ready, and for 15 word clocks after.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_sampler2 #(
    parameter integer NTAP = 5
) (
    input  wire        clk600,
    input  wire        clk150,
    input  wire        refclk,                      // 200 MHz, IDELAYCTRL reference
    input  wire        locked,                      // the MMCM of all three clocks, asynchronous
    input  wire        tmds_clk_p,
    input  wire        tmds_clk_n,
    input  wire [2:0]  tmds_d_p,
    input  wire [2:0]  tmds_d_n,
    output wire [15:0] q_clk,                       // bit 15 = oldest
    output wire [15:0] q_d0,
    output wire [15:0] q_d1,
    output wire [15:0] q_d2,
    output wire [7:0]  p_clk,                       // true samples alone, bit 7 = oldest
    output wire [7:0]  p_d0,
    output wire [7:0]  p_d1,
    output wire [7:0]  p_d2,
    output wire        ready                        // locked and IDELAYCTRL ready, synchronised to clk150
);
    // IDELAYCTRL: reset for 32 reference clocks after the MMCM locks
    (* ASYNC_REG = "TRUE" *) reg rl1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg rl2 = 1'b0;
    reg [5:0] dctl_cnt = 6'd0;
    always @(posedge refclk) begin
        rl1 <= locked;
        rl2 <= rl1;
        if (!rl2) dctl_cnt <= 6'd0;
        else if (dctl_cnt != 6'd63) dctl_cnt <= dctl_cnt + 6'd1;
    end
    wire dctl_rdy;
    IDELAYCTRL u_dctl (.REFCLK(refclk), .RST(dctl_cnt < 6'd32), .RDY(dctl_rdy));

    (* ASYNC_REG = "TRUE" *) reg lk1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg lk2 = 1'b0;
    reg [3:0] rst_cnt = 4'd0;
    reg       is_rst = 1'b1;
    always @(posedge clk150) begin
        lk1 <= locked && dctl_rdy;
        lk2 <= lk1;
        if (!lk2) begin
            rst_cnt <= 4'd0;
            is_rst <= 1'b1;
        end else if (rst_cnt != 4'hF) begin
            rst_cnt <= rst_cnt + 4'd1;
        end else begin
            is_rst <= 1'b0;
        end
    end
    assign ready = lk2 && !is_rst;

    wire [3:0] pin_p = {tmds_d_p, tmds_clk_p};
    wire [3:0] pin_n = {tmds_d_n, tmds_clk_n};
    wire [15:0] q [0:3];
    wire [7:0]  qa [0:3];
    wire [7:0]  qb [0:3];
    genvar g, k;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_pair
            wire o, ob, od, obd;
            IBUFDS_DIFF_OUT u_ibuf (.I(pin_p[g]), .IB(pin_n[g]), .O(o), .OB(ob));
            IDELAYE2 #(
                .IDELAY_TYPE("FIXED"), .IDELAY_VALUE(0), .DELAY_SRC("IDATAIN"), .HIGH_PERFORMANCE_MODE("TRUE"),
                .REFCLK_FREQUENCY(200.0), .SIGNAL_PATTERN("DATA"), .CINVCTRL_SEL("FALSE"), .PIPE_SEL("FALSE")
            ) u_dly_a (
                .IDATAIN(o), .DATAOUT(od), .C(1'b0), .CE(1'b0), .INC(1'b0), .LD(1'b0), .LDPIPEEN(1'b0),
                .CNTVALUEIN(5'd0), .CNTVALUEOUT(), .DATAIN(1'b0), .CINVCTRL(1'b0), .REGRST(1'b0)
            );
            IDELAYE2 #(
                .IDELAY_TYPE("FIXED"), .IDELAY_VALUE(NTAP), .DELAY_SRC("IDATAIN"), .HIGH_PERFORMANCE_MODE("TRUE"),
                .REFCLK_FREQUENCY(200.0), .SIGNAL_PATTERN("DATA"), .CINVCTRL_SEL("FALSE"), .PIPE_SEL("FALSE")
            ) u_dly_b (
                .IDATAIN(ob), .DATAOUT(obd), .C(1'b0), .CE(1'b0), .INC(1'b0), .LD(1'b0), .LDPIPEEN(1'b0),
                .CNTVALUEIN(5'd0), .CNTVALUEOUT(), .DATAIN(1'b0), .CINVCTRL(1'b0), .REGRST(1'b0)
            );
            ISERDESE2 #(
                .DATA_RATE("DDR"), .DATA_WIDTH(8), .INTERFACE_TYPE("NETWORKING"), .IOBDELAY("IFD"),
                .NUM_CE(1), .OFB_USED("FALSE"), .SERDES_MODE("MASTER"),
                .DYN_CLKDIV_INV_EN("FALSE"), .DYN_CLK_INV_EN("FALSE")
            ) u_is_a (
                .D(1'b0), .DDLY(od), .CLK(clk600), .CLKB(~clk600), .CLKDIV(clk150), .CLKDIVP(1'b0),
                .CE1(1'b1), .CE2(1'b1), .RST(is_rst), .BITSLIP(1'b0), .OCLK(1'b0), .OCLKB(1'b0),
                .DYNCLKDIVSEL(1'b0), .DYNCLKSEL(1'b0), .OFB(1'b0), .SHIFTIN1(1'b0), .SHIFTIN2(1'b0),
                .Q1(qa[g][0]), .Q2(qa[g][1]), .Q3(qa[g][2]), .Q4(qa[g][3]),
                .Q5(qa[g][4]), .Q6(qa[g][5]), .Q7(qa[g][6]), .Q8(qa[g][7]),
                .O(), .SHIFTOUT1(), .SHIFTOUT2()
            );
            ISERDESE2 #(
                .DATA_RATE("DDR"), .DATA_WIDTH(8), .INTERFACE_TYPE("NETWORKING"), .IOBDELAY("IFD"),
                .NUM_CE(1), .OFB_USED("FALSE"), .SERDES_MODE("MASTER"),
                .DYN_CLKDIV_INV_EN("FALSE"), .DYN_CLK_INV_EN("FALSE")
            ) u_is_b (
                .D(1'b0), .DDLY(obd), .CLK(clk600), .CLKB(~clk600), .CLKDIV(clk150), .CLKDIVP(1'b0),
                .CE1(1'b1), .CE2(1'b1), .RST(is_rst), .BITSLIP(1'b0), .OCLK(1'b0), .OCLKB(1'b0),
                .DYNCLKDIVSEL(1'b0), .DYNCLKSEL(1'b0), .OFB(1'b0), .SHIFTIN1(1'b0), .SHIFTIN2(1'b0),
                .Q1(qb[g][0]), .Q2(qb[g][1]), .Q3(qb[g][2]), .Q4(qb[g][3]),
                .Q5(qb[g][4]), .Q6(qb[g][5]), .Q7(qb[g][6]), .Q8(qb[g][7]),
                .O(), .SHIFTOUT1(), .SHIFTOUT2()
            );
            for (k = 0; k < 8; k = k + 1) begin : g_mix
                assign q[g][2 * k]     = qa[g][k];
                assign q[g][2 * k + 1] = ~qb[g][k];
            end
        end
    endgenerate
    assign q_clk = q[0];
    assign q_d0  = q[1];
    assign q_d1  = q[2];
    assign q_d2  = q[3];
    assign p_clk = qa[0];
    assign p_d0  = qa[1];
    assign p_d1  = qa[2];
    assign p_d2  = qa[3];
endmodule

`default_nettype wire
