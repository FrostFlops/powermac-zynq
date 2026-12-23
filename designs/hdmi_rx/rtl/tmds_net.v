// Echo canceller, second part: a small neural network decides the two least certain bits of every word of one lane
// once more, with more to look at than tmds_eq has for all bits: the 15 samples around the bit (0.42 ns apart, not only
// the majority of the middle 5), where between two samples the bit's centre lies, and the signs of the bits 3 later to
// 31 earlier.
//
// NET_N rectified sums and a weighted sum of them (gen_tmds_eq.py, which trains the weights and is the bit-exact
// model), all in tables: a sum adds 11 table values of 6 bits (5 tables of three samples and the position, 6 of six
// signs), is shifted right and clipped to 0 .. 15, and picks one of 16 output values of 8 bits. The sign of the total
// is the new bit (0 keeps it), its size up to 15 the new certainty.
//
// One network serves both bits: it runs on clk2, twice clk and from the same MMCM. Its samples come from a ring of the
// last 4096, written as they leave tmds_sampler2; start and step (tmds_osrx) say where in it a bit lies. The bits are
// the same ones tmds_osrx reads: start + (phase * step / 32 + k * step + 128) / 256.
// Not a clock-enable pipeline: ce_i marks a new word (at most one per clk), it leaves with ce_o when the word after it
// has come in (whose first bits it needs), and LATENCY clocks. side_o: whatever comes with the word.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_net #(
    parameter integer PASS = 0,
    parameter integer SIDE = 1
) (
    input  wire        clk2,
    input  wire [15:0] q,                           // clk2: samples 16 * wcnt .. + 15, bit 15 the oldest
    input  wire [7:0]  wcnt,
    input  wire        clk,
    input  wire [4:0]  phase,                       // of the lane, 1/32 of a bit; quasi-static
    input  wire        ce_i,
    input  wire [9:0]  word_i,
    input  wire [39:0] mag_i,
    input  wire [11:0] start_i,                     // number of the period's first sample
    input  wire [11:0] step_i,                      // 1/256 samples per bit
    input  wire [SIDE-1:0] side_i,
    output reg         ce_o = 1'b0,
    output reg  [9:0]  word_o = 10'd0,
    output reg  [39:0] mag_o = 40'd0,
    output wire [11:0] start_o,
    output wire [11:0] step_o,
    output wire [SIDE-1:0] side_o
);
    `include "tmds_eq_tables.vh"

    // ---- the word and its neighbours, as in tmds_eq_stage ----
    reg [59:0] s = 60'd0;                           // {word n+1, n, n-1 .. n-4}
    reg [39:0] m0 = 40'd0, m1 = 40'd0;              // certainties of n+1, n
    reg [24+SIDE-1:0] x0 = 0, x1 = 0;               // {side, step, start} of n+1, n
    reg        v0 = 1'b0;
    always @(posedge clk) begin
        v0 <= ce_i;
        if (ce_i) begin
            s  <= {word_i, s[59:10]};
            m0 <= mag_i;
            m1 <= m0;
            x0 <= {side_i, step_i, start_i};
            x1 <= x0;
        end
    end

    // ---- the two least certain bits, one per clock ----
    wire [3:0] at0, at1, val0, val1;
    reg  [3:0] p_i0 = 4'd0, e_i0 = 4'd0, e_i1 = 4'd0;
    reg        p_v = 1'b0, e_v = 1'b0;
    reg [59:0] p_s = 60'd0, e_s = 60'd0;
    reg [39:0] p_m = 40'd0, e_m = 40'd0;
    reg [24+SIDE-1:0] p_x = 0, e_x = 0;
    reg [11:0] e_ph = 12'd0;                        // phase / 32 of a bit, 1/256 samples
    wire [16:0] ph_prod = phase * p_x[23:12];
    tmds_least u_l0 (.mag(m1), .mask(10'd0), .at(at0), .value(val0));
    tmds_least u_l1 (.mag(p_m), .mask(10'd1 << p_i0), .at(at1), .value(val1));
    reg        tog = 1'b0;                          // changes with every clk, tells clk2 its halves apart
    always @(posedge clk) begin
        tog  <= !tog;
        p_v  <= v0;
        p_s  <= s;
        p_m  <= m1;
        p_x  <= x1;
        p_i0 <= at0;
        e_v  <= p_v;
        e_s  <= p_s;
        e_m  <= p_m;
        e_x  <= p_x;
        e_i0 <= p_i0;
        e_i1 <= at1;
        e_ph <= ph_prod[16:5];
    end

    // ---- clk2: first the bit e_i0, then e_i1 ----
    reg        tog_q = 1'b0;
    reg [3:0]  c1_k = 4'd0;
    reg [59:0] c1_s = 60'd0;
    reg [11:0] c1_step = 12'd0, c1_ph = 12'd0, c1_st = 12'd0, c2_ph = 12'd0, c2_st = 12'd0, c3_st = 12'd0;
    reg [15:0] c2_ks = 16'd0;
    reg [15:0] c3_pos = 16'd0;
    reg [33:0] c2_h = 34'd0;                        // [0] 3 later, [2] 1 later, [3] 1 earlier .. [33] 31 earlier
    wire [59:0] c1_sh = c1_s >> c1_k;               // bit k at 40
    reg [11:0] c4_a = 12'd0;
    reg [2:0]  c4_f = 3'd0, c5_f = 3'd0, c6_f = 3'd0, c7_f = 3'd0, c8_f = 3'd0, c9_f = 3'd0;
    reg [6:0]  c5_ae = 7'd0, c5_ao = 7'd0;
    reg [4:0]  c5_b = 5'd0, c6_b = 5'd0, c7_b = 5'd0;
    reg [3:0]  c8_b = 4'd0;
    (* ram_style = "block" *) reg [15:0] even [0:127];
    (* ram_style = "block" *) reg [15:0] odd [0:127];
    reg [15:0] c6_e = 16'd0, c6_o = 16'd0, c7_e = 16'd0, c7_o = 16'd0;
    reg [31:0] c8_w = 32'd0;                        // two sample words, oldest sample in bit 31
    reg [14:0] c9_r = 15'd0;                        // the 15 samples, oldest in bit 0
    integer i;
    initial for (i = 0; i < 128; i = i + 1) begin even[i] = 16'd0; odd[i] = 16'd0; end
    always @(posedge clk2) begin
        if (!wcnt[0]) even[wcnt[7:1]] <= q;
        if (wcnt[0])  odd[wcnt[7:1]]  <= q;
        c6_e <= even[c5_ae];
        c6_o <= odd[c5_ao];
    end
    always @(posedge clk2) begin
        tog_q   <= tog;
        c1_k    <= (tog != tog_q) ? e_i0 : e_i1;
        c1_s    <= e_s;
        c1_step <= e_x[23:12];
        c1_st   <= e_x[11:0];
        c1_ph   <= e_ph;
        c2_ks   <= c1_k * c1_step;
        c2_ph   <= c1_ph;
        c2_st   <= c1_st;
        for (i = 0; i < 3; i = i + 1)  c2_h[i] <= c1_sh[43 - i];
        for (i = 3; i < 34; i = i + 1) c2_h[i] <= c1_sh[42 - i];
        c3_pos  <= c2_ks + {4'd0, c2_ph} + 16'd128;
        c3_st   <= c2_st;
        c4_a    <= c3_st + {4'd0, c3_pos[15:8]} - 12'd7;
        c4_f    <= c3_pos[7:5];
        c5_ae   <= c4_a[11:5] + {6'd0, c4_a[4]};    // the even word at or after the first sample
        c5_ao   <= c4_a[11:5];
        c5_b    <= c4_a[4:0];
        c5_f    <= c4_f;
        c6_b    <= c5_b;
        c6_f    <= c5_f;
        c7_e    <= c6_e;
        c7_o    <= c6_o;
        c7_b    <= c6_b;
        c7_f    <= c6_f;
        c8_w    <= c7_b[4] ? {c7_o, c7_e} : {c7_e, c7_o};
        c8_b    <= c7_b[3:0];
        c8_f    <= c7_f;
        for (i = 0; i < 15; i = i + 1) c9_r[i] <= c8_w[5'd31 - {1'b0, c8_b} - i[4:0]];
        c9_f    <= c8_f;
    end
    reg [33:0] hd [0:6];                            // the signs beside c9_r
    initial for (i = 0; i < 7; i = i + 1) hd[i] = 34'd0;
    always @(posedge clk2) begin
        hd[0] <= c2_h;
        for (i = 1; i < 7; i = i + 1) hd[i] <= hd[i - 1];
    end
    wire [35:0] h = {2'b00, hd[6]};

    wire [5:0] adr [0:10];
    wire signed [7:0] t2 [0:NET_N-1];               // c15
    genvar g, j;
    generate
        for (g = 0; g < 5; g = g + 1) begin : g_ar
            assign adr[g] = {c9_f, c9_r[3 * g +: 3]};
        end
        for (g = 0; g < 6; g = g + 1) begin : g_as
            assign adr[5 + g] = h[6 * g +: 6];
        end
        for (j = 0; j < NET_N; j = j + 1) begin : g_n
            localparam [4223:0] TJ = NET_T1[4224 * (NET_N * PASS + j) +: 4224];
            localparam [3:0]    SH = NET_SH[4 * (NET_N * PASS + j) +: 4];
            localparam [127:0]  TO = NET_T2[128 * (NET_N * PASS + j) +: 128];
            wire signed [5:0] w [0:10];
            for (g = 0; g < 11; g = g + 1) begin : g_t
                localparam [383:0] T = TJ[384 * g +: 384];
                reg signed [5:0] r = 6'sd0;
                always @(posedge clk2) r <= T[6 * adr[g] +: 6];              // c10
                assign w[g] = r;
            end
            reg signed [7:0] a0 = 8'sd0, a1 = 8'sd0, a2 = 8'sd0, a3 = 8'sd0;
            reg signed [8:0] b0 = 9'sd0, b1 = 9'sd0;
            reg signed [9:0] sum = 10'sd0;
            wire signed [9:0] sr = sum >>> SH;
            reg [3:0] act = 4'd0;
            reg signed [7:0] o = 8'sd0;
            always @(posedge clk2) begin
                a0  <= w[0] + w[1] + w[2];          // c11
                a1  <= w[3] + w[4] + w[5];
                a2  <= w[6] + w[7] + w[8];
                a3  <= w[9] + w[10];
                b0  <= a0 + a1;                     // c12
                b1  <= a2 + a3;
                sum <= b0 + b1;                     // c13
                act <= sr[9] ? 4'd0 : (|sr[8:4]) ? 4'd15 : sr[3:0];          // c14
                o   <= TO[8 * act +: 8];            // c15
            end
            assign t2[j] = o;
        end
    endgenerate
    // NET_N = 8
    localparam signed [7:0] CONST = NET_C[8 * PASS +: 8];
    reg signed [9:0]  y0 = 10'sd0, y1 = 10'sd0, y2 = 10'sd0;
    reg signed [11:0] y = 12'sd0;
    wire [11:0] ya = y[11] ? -y : y;
    reg [5:0] r18 = 6'd0, r19 = 6'd0;               // {zero, new bit, certainty}
    always @(posedge clk2) begin
        y0  <= t2[0] + t2[1] + t2[2];               // c16
        y1  <= t2[3] + t2[4] + t2[5];
        y2  <= t2[6] + t2[7] + CONST;
        y   <= y0 + y1 + y2;                        // c17
        r18 <= {y == 12'sd0, !y[11], (|ya[11:4]) ? 4'd15 : ya[3:0]};
        r19 <= r18;
    end

    // ---- back on clk, 10 clocks after e_*: r19 holds the result of e_i0, r18 that of e_i1 ----
    localparam integer D = 10;
    localparam integer WD = 1 + 10 + 40 + 8 + 24 + SIDE;
    wire [WD-1:0] di = {e_x, e_i1, e_i0, e_m, e_s[49:40], e_v};
    wire [WD-1:0] dq;
    genvar b;
    generate
        for (b = 0; b < WD; b = b + 1) begin : g_d
            reg [D-2:0] d = {D-1{1'b0}};
            always @(posedge clk) d <= {d[D-3:0], di[b]};
            assign dq[b] = d[D-2];
        end
    endgenerate
    reg [WD-1:0] f = {WD{1'b0}};
    reg [5:0]    f0 = 6'd0, f1 = 6'd0;
    reg [24+SIDE-1:0] xo = 0;
    wire [3:0] fi0 = f[51 +: 4], fi1 = f[55 +: 4];
    always @(posedge clk) begin
        f    <= dq;
        f0   <= r19;
        f1   <= r18;
        ce_o <= f[0];
        if (f[0]) begin
            xo     <= f[59 +: 24+SIDE];
            word_o <= f[10:1];
            mag_o  <= f[50:11];
            if (!f0[5]) word_o[fi0] <= f0[4];
            if (!f1[5]) word_o[fi1] <= f1[4];
            mag_o[4 * fi0 +: 4] <= f0[3:0];
            mag_o[4 * fi1 +: 4] <= f1[3:0];
        end
    end
    assign start_o = xo[11:0];
    assign step_o  = xo[23:12];
    assign side_o  = xo[24 +: SIDE];
endmodule

`default_nettype wire
