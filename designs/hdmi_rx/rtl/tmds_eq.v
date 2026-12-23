// Echo canceller for the words of tmds_osrx, first part: decides every bit again from its own samples and its
// neighbours.
//
// The J7 end of the HDMI cable reflects, and so does the source: with the converter of 2026-12-21 every edge comes
// back about 8, 16 and 25 bits later (15.4 ns per round trip on 1.5 m of cable) and flips bits there. A monitor's
// receiver is matched and equalised; here the comparator of the FPGA input has already made ones and zeros of it,
// but the bits that cause the echo are known. Each stage computes, for every bit,
//     y = f0(own majority and certainty, the bits 2 and 1 later, 1 earlier) + f1(2..7 earlier) + ... + f5(26..31)
// from tables of 64 signed bytes (tmds_eq_tables.vh, trained on ILA captures by gen_tmds_eq.py; six inputs = one
// LUT per table bit), and the sign of y is the new bit (y = 0 keeps it). The next stage sees the improved bits as
// neighbours, still with the received samples of the bit itself. No feedback: a plain pipeline. mag_eq is |y| up to
// 15, for tmds_net, which takes the least certain bits from here.
//
// Bits are numbered along the wire over word boundaries (the boundary need not be the transmitter's), so it sits
// before the aligner. All three lanes use the same weights. word_rx / conf_rx are the received words with the same
// delay, side_o whatever comes with the words. Everything moves on ce; ce_o marks new output, one clock after ce,
// 4 * STAGES + 1 words late.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_eq_stage #(
    parameter integer STAGE = 0
) (
    input  wire        clk,
    input  wire        ce,
    input  wire [9:0]  sign_i,                      // the bits as decided so far, bit 0 first on the wire
    input  wire [9:0]  word_i,                      // the bits as received (majority of the samples) ...
    input  wire [19:0] conf_i,                      // ... and their certainty (0, 1, 2)
    output reg  [9:0]  sign_o = 10'd0,
    output wire [9:0]  word_o,                      // received bits and certainty, delayed as sign_o
    output wire [19:0] conf_o,
    output reg  [39:0] mag_o = 40'd0                // certainty of sign_o
);
    `include "tmds_eq_tables.vh"
    localparam [6*64*8-1:0] TAB = EQ_TAB[6*64*8*STAGE +: 6*64*8];

    // s = {word n+1, n, n-1 .. n-4}: bit k of the current word n at 40 + k, later bits above it, earlier ones below
    reg [59:0] s = 60'd0;
    reg [9:0]  w0 = 10'd0, w1 = 10'd0, w2 = 10'd0, w3 = 10'd0;
    reg [19:0] c0 = 20'd0, c1 = 20'd0, c2 = 20'd0, c3 = 20'd0;
    reg [9:0]  k2 = 10'd0;                          // the current bits beside the table values
    always @(posedge clk) if (ce) begin
        s  <= {sign_i, s[59:10]};
        w0 <= word_i;  c0 <= conf_i;                // word n+1
        w1 <= w0;      c1 <= c0;                    // word n
        w2 <= w1;      c2 <= c1;
        w3 <= w2;      c3 <= c2;
        k2 <= s[49:40];
    end
    assign word_o = w3;
    assign conf_o = c3;

    genvar k, g;
    generate
        for (k = 0; k < 10; k = k + 1) begin : g_bit
            wire [5:0] a [0:5];
            assign a[0] = {s[39 + k], s[41 + k], s[42 + k], c1[2 * k +: 2], w1[k]};
            for (g = 1; g < 6; g = g + 1) begin : g_adr
                // address bit i: the bit 6g - 4 + i earlier
                assign a[g] = {s[40 + k - 6 * g - 1], s[40 + k - 6 * g], s[40 + k - 6 * g + 1],
                               s[40 + k - 6 * g + 2], s[40 + k - 6 * g + 3], s[40 + k - 6 * g + 4]};
            end
            wire signed [7:0] v [0:5];
            for (g = 0; g < 6; g = g + 1) begin : g_tab
                localparam [511:0] T = TAB[512 * g +: 512];
                assign v[g] = T[8 * a[g] +: 8];
            end
            reg signed [7:0] r0 = 8'sd0, r1 = 8'sd0, r2 = 8'sd0, r3 = 8'sd0, r4 = 8'sd0, r5 = 8'sd0;
            wire signed [10:0] y = r0 + r1 + r2 + r3 + r4 + r5;
            wire [10:0] mag = y[10] ? -y : y;
            always @(posedge clk) if (ce) begin
                r0 <= v[0]; r1 <= v[1]; r2 <= v[2]; r3 <= v[3]; r4 <= v[4]; r5 <= v[5];
                sign_o[k] <= (y == 11'sd0) ? k2[k] : !y[10];
                mag_o[4 * k +: 4] <= (mag > 11'd15) ? 4'd15 : mag[3:0];
            end
        end
    endgenerate
endmodule

module tmds_eq #(
    parameter integer STAGES = 2,                   // at most the number of stages in the tables
    parameter integer SIDE = 1
) (
    input  wire        clk,
    input  wire        ce,
    input  wire [29:0] word,                        // as tmds_osrx: lane 0 in the low bits
    input  wire [59:0] conf,
    input  wire [SIDE-1:0] side,
    output reg  [29:0] word_rx = 30'd0,             // as received
    output reg  [59:0] conf_rx = 60'd0,
    output reg  [29:0] word_eq = 30'd0,             // as decided
    output reg  [119:0] mag_eq = 120'd0,
    output reg  [SIDE-1:0] side_o = {SIDE{1'b0}},
    output reg         ce_o = 1'b0
);
    always @(posedge clk) ce_o <= ce;
    genvar l, n;
    generate
        for (n = 0; n < SIDE; n = n + 1) begin : g_side
            reg [4*STAGES-1:0] d = {4*STAGES{1'b0}};
            always @(posedge clk) if (ce) begin
                d <= {d[4*STAGES-2:0], side[n]};
                side_o[n] <= d[4*STAGES-1];
            end
        end
        for (l = 0; l < 3; l = l + 1) begin : g_lane
            wire [9:0]  sg [0:STAGES];
            wire [9:0]  wd [0:STAGES];
            wire [19:0] cf [0:STAGES];
            wire [39:0] mg [0:STAGES];
            assign sg[0] = word[10 * l +: 10];
            assign wd[0] = word[10 * l +: 10];
            assign cf[0] = conf[20 * l +: 20];
            assign mg[0] = 40'd0;
            for (n = 0; n < STAGES; n = n + 1) begin : g_stage
                tmds_eq_stage #(.STAGE(n)) u_stage (
                    .clk(clk), .ce(ce), .sign_i(sg[n]), .word_i(wd[n]), .conf_i(cf[n]),
                    .sign_o(sg[n + 1]), .word_o(wd[n + 1]), .conf_o(cf[n + 1]), .mag_o(mg[n + 1])
                );
            end
            always @(posedge clk) if (ce) begin
                word_rx[10 * l +: 10] <= wd[STAGES];
                conf_rx[20 * l +: 20] <= cf[STAGES];
                word_eq[10 * l +: 10] <= sg[STAGES];
                mag_eq[40 * l +: 40]  <= mg[STAGES];
            end
        end
    endgenerate
endmodule

// Switches the echo canceller. Its weights sit at fixed bit distances, so they fit one pixel clock, and on a link
// without that echo they make errors (offline: 1 to 2 % wrong words on a clean 51.46 MHz link, over 10 % at 64.9 MHz).
// So: off while the clock period is more than 1/32 away from the one of the training captures; on during the
// alignment sweep otherwise; and once a lane is aligned, both versions of its words are checked over
// 2^WINDOW_LOG2 words: off when the canceller gives no fewer invalid words than were received, on when it gives less
// than half of them (and at least 1/256 of the words better), else as it was. A word that is a control token in the
// other version only counts as invalid too: a cable can turn all tokens of a lane into other valid words. The phase found through the canceller
// is a poor one for a lane that then does without it (eyes of 1 to 3 phases instead of 13 to 20 in tb_osrx), so the
// first time a lane is switched off, resweep asks for one more sweep, with the canceller off on the lanes that do
// not want it. off_all = 1 forces it off.
module tmds_eq_auto #(
    parameter integer WINDOW_LOG2 = 16
) (
    input  wire        clk,
    input  wire        ce,                          // with word_rx / word_eq (the latter after tmds_net)
    input  wire        off_all,
    input  wire        start,                       // somebody else starts a sweep: judge from the beginning
    input  wire        hold,                        // words not trustworthy: start the count again
    input  wire [11:0] period16,                    // from tmds_osrx (a clock of the same MMCM)
    input  wire [29:0] word_rx,
    input  wire [29:0] word_eq,
    input  wire [2:0]  aligned,
    input  wire [11:0] eye_off,
    output reg  [2:0]  off = 3'b111,
    output reg         resweep = 1'b0               // high for 16 clocks: start a sweep
);
    `include "tmds_tables.vh"
    `include "tmds_eq_tables.vh"
    localparam integer W = WINDOW_LOG2 + 1;
    localparam [11:0] P_LO = EQ_PERIOD16 - EQ_PERIOD16 / 32, P_HI = EQ_PERIOD16 + EQ_PERIOD16 / 32;
    reg [11:0] p1 = 12'd0;
    reg        near = 1'b0;
    always @(posedge clk) begin
        p1   <= period16;
        near <= (p1 >= P_LO) && (p1 <= P_HI);
    end
    reg [2:0] clean = 3'b000;                       // lanes found better without the canceller
    reg [2:0] drop = 3'b000, take = 3'b000;         // decisions of the last window
    reg       tried = 1'b0;                         // the extra sweep has been asked for
    reg [9:0] dly = 10'd0;                          // lets all lanes finish the window
    always @(posedge clk) begin
        resweep <= 1'b0;
        clean   <= (clean | drop) & ~take;
        if (start) begin
            clean <= 3'b000;
            tried <= 1'b0;
            dly   <= 10'd0;
        end else if (!tried) begin
            if (dly < 10'd1008 && (clean == 3'b000 || aligned != 3'b111))
                dly <= 10'd0;
            else begin
                dly <= dly + 10'd1;
                if (dly == 10'd1023) tried <= 1'b1;
                if (dly >= 10'd1008) resweep <= 1'b1;
            end
        end
    end
    function token(input [9:0] w);
        token = w == 10'b1101010100 || w == 10'b0010101011 || w == 10'b0101010100 || w == 10'b1010101011;
    endfunction
    genvar l;
    generate
        for (l = 0; l < 3; l = l + 1) begin : g_lane
            reg  [19:0] sr = 20'd0, se = 20'd0;     // the last two words, as in tmds_align
            reg  [9:0]  wr = 10'd0, we = 10'd0;
            reg         br = 1'b0, be = 1'b0;
            reg  [W-1:0] n = {W{1'b0}}, nr = {W{1'b0}}, ne = {W{1'b0}};
            reg         on = 1'b0;
            reg         late = 1'b0;                // this window began at the end of a hold: tmds_align is finding
                                                    // the word boundary again, eye_off may be wrong; not judged
            wire [3:0]  o = eye_off[4 * l +: 4];
            always @(posedge clk) begin
                if (ce) begin
                    sr <= {word_rx[10 * l +: 10], sr[19:10]};
                    se <= {word_eq[10 * l +: 10], se[19:10]};
                    wr <= sr[o +: 10];
                    we <= se[o +: 10];
                    br <= !TMDS_VALID[wr] || (token(we) && !token(wr));
                    be <= !TMDS_VALID[we] || (token(wr) && !token(we));
                end
                drop[l] <= 1'b0;
                take[l] <= 1'b0;
                if (!near) begin
                    on <= 1'b0;
                    n  <= {W{1'b0}};
                end else if (!aligned[l]) begin
                    on <= !clean[l];
                    n  <= {W{1'b0}};
                    late <= 1'b0;
                end else if (hold) begin
                    n    <= {W{1'b0}};
                    late <= 1'b1;
                end else if (ce) begin
                    if (n == {W{1'b0}}) begin
                        nr <= {W{1'b0}};
                        ne <= {W{1'b0}};
                        n  <= n + 1'b1;
                    end else if (!n[W-1]) begin
                        nr <= nr + br;
                        ne <= ne + be;
                        n  <= n + 1'b1;
                    end else begin
                        n <= {W{1'b0}};
                        late <= 1'b0;
                        if (!late && ne >= nr) begin
                            on <= 1'b0;
                            drop[l] <= on;
                        end else if (!late && nr > {ne, 1'b0} + (1 << (WINDOW_LOG2 - 8))) begin
                            on <= 1'b1;
                            take[l] <= 1'b1;
                        end
                    end
                end
                off[l] <= off_all || !on;
            end
        end
    endgenerate
endmodule

`default_nettype wire
