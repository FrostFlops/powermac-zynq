// Oversampling TMDS front end: recovers the 10-bit words of the three data pairs from the 2.4 GS/s samples of
// tmds_sampler2 (sixteen samples per 150 MHz clock per pair) by following every single edge of the TMDS clock,
// instead of an MMCM. For sources whose clock and data jitter together faster than an MMCM can follow (the
// VGA-to-HDMI converter of 2026-12-18).
//
// Clock pair: a rising edge is the first 0-to-1 step in a word after which the clock stays high for 4 samples
// (1.7 ns; found one word late, with the next word as lookahead), so the sub-nanosecond glitches seen after clock
// edges never count; it is accepted only if it comes at least 7/8 of the average period after the last accepted
// one (longer disturbances; when the first rise of a word is rejected, its second one is tried). The average
// period (the sum of the last 16 periods of 24 to 96 samples, missed edges included) follows the accepted edges.
// Every accepted edge closes a period of P samples; for lane l, bit k is read at
//     start + round((k + phase_l / 32) * P / 10)
// samples after the period's start edge (phase_l from the lane's aligner, 0..31, in place of an IDELAY tap), so
// the bits follow the period's own length. On the converter's capture of 2026-12-18 (1.2 GS/s, 10 pF across the
// clock pair) this gave 0.7 / 0.6 % invalid words on D1 / D2, against 1.2 / 1.0 % with the average period as
// spacing: its data follows the clock's period-to-period changes. A period longer than 1.5 average periods (a
// missed edge) gives two words of P / 2. Pixel clocks from 25 to 100 MHz (24 to 96 samples per period).
// Each bit is the majority of the 5 samples around its position, and comes with its certainty (conf: 0, 1, 2 for
// 3, 4, 5 samples agreeing): on the converter of 2026-12-18 most wrong bits are short pulses that only part of
// their cell shows (intersymbol interference), which tmds_core can use to correct invalid words.
// Recovery: an average that has grown beyond the real period (a disturbed clock, e.g. while the source's supply
// was changed on 2026-12-19) would reject the real edges and keep itself there. So when more rising steps are
// rejected than edges accepted over 256 accepted edges, the average starts again from 24 samples. stable = 0
// after such a restart until a clean window of 256 edges, and while no edge comes for 256 clocks (for
// tmds_core's hold).
// Output: one word per lane (with conf) and a ce pulse per period, bit 0 = first bit of the period. The word
// boundary is wherever the transmitter put it relative to its clock edge, which the aligner's bit-offset search
// takes care of.
// For tmds_net, which looks at the samples around single bits once more: wcnt numbers the sample words (q_* of this
// clock hold samples 16 * wcnt .. 16 * wcnt + 15), and each word comes with the number of its period's first sample
// (wstart) and the P / 10 its bits were spaced with (wstep, 1/256 samples), all modulo 4096 samples.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_osrx (
    input  wire        clk,                         // 150 MHz word clock of tmds_sampler2
    input  wire [15:0] q_clk,                       // samples, bit 15 = oldest
    input  wire [15:0] q_d0,
    input  wire [15:0] q_d1,
    input  wire [15:0] q_d2,
    input  wire [14:0] phase,                       // 5 bits per lane, lane 0 in the low bits
    output reg  [29:0] word = 30'd0,                // lane 0 in the low bits
    output reg  [59:0] conf = 60'd0,                // two bits per word bit, same order
    output reg         ce = 1'b0,
    output wire [7:0]  wcnt,
    output reg  [11:0] wstart = 12'd0,
    output reg  [11:0] wstep = 12'd0,
    output reg  [31:0] n_edges = 32'd0,             // accepted clock edges
    output reg  [31:0] n_rejected = 32'd0,          // rising steps thrown away (too soon)
    output reg  [31:0] n_long = 32'd0,              // periods that gave two words
    output reg  [31:0] n_restart = 32'd0,           // restarts of the average period
    output reg  [11:0] period16 = 12'd0,            // average period in 1/16 samples
    output reg         stable = 1'b0                // see above
);
    localparam integer H = 128;                     // samples of history per pair
    localparam [15:0] PMIN = 16'd24, PMAX = 16'd96;

    // ---- sample history: h[i] = sample i samples before the newest ----
    reg [H-1:0] hc = {H{1'b0}}, h0 = {H{1'b0}}, h1 = {H{1'b0}}, h2 = {H{1'b0}};
    reg [15:0] w = 16'd0;                           // word counter: newest sample of q has index 16*w + 15
    assign wcnt = w[7:0];
    // the previous word (hc[15:0], index w - 1) with the sample before it and three of the current word:
    // x[19] oldest .. x[0]; sample m of the previous word (0 = oldest) is x[18-m]
    wire [19:0] x = {hc[16:0], q_clk[15:13]};
    // the first two rising steps in time order that stay high for 4 samples
    reg [15:0] rm;                                  // rm[m]: a rise at sample m of the word (0 = oldest)
    reg        rise, rise2;
    reg [3:0]  rpos, rpos2;
    integer m;
    always @* begin
        for (m = 0; m < 16; m = m + 1)
            rm[m] = !x[19 - m] && x[18 - m] && x[17 - m] && x[16 - m] && x[15 - m];
        rise = 1'b0;
        rpos = 4'd0;
        for (m = 15; m >= 0; m = m - 1)
            if (rm[m]) begin
                rise = 1'b1;
                rpos = m[3:0];
            end
        rise2 = 1'b0;
        rpos2 = 4'd0;
        for (m = 15; m >= 0; m = m - 1)
            if (rm[m] && m[3:0] > rpos) begin
                rise2 = 1'b1;
                rpos2 = m[3:0];
            end
    end

    // stage 0: the rising steps of the previous word (the snapshot h one clock later ends with the current word)
    reg        r_rise = 1'b0, r_rise2 = 1'b0;
    reg [15:0] r_e = 16'd0, r_e2 = 16'd0, r_now = 16'd0;  // absolute sample indices (wrap; only differences count)
    always @(posedge clk) begin
        w  <= w + 16'd1;
        hc <= {hc[H-17:0], q_clk};
        h0 <= {h0[H-17:0], q_d0};
        h1 <= {h1[H-17:0], q_d1};
        h2 <= {h2[H-17:0], q_d2};
        r_rise <= rise;
        r_rise2 <= rise2;
        r_e    <= {w[11:0] - 12'd1, rpos};
        r_e2   <= {w[11:0] - 12'd1, rpos2};
        r_now  <= {w[11:0], 4'd15};
    end

    // The snapshots of the history (384 bits per stage) only move when a word needs them: less switching, less heat.

    // stage A: accept or reject the step; an accepted edge closes a period. h is the snapshot of r_now.
    reg [15:0] e_last = 16'd0;
    reg        have_last = 1'b0;
    reg [15:0] pthr = 16'd21;                       // 7/8 of the average period
    reg [15:0] plong = 16'd36;                      // 1.5 average periods
    // every compare for both candidates in parallel, then only the one-bit results are selected
    wire [15:0] dist1 = r_e - e_last, dist2 = r_e2 - e_last;
    wire        ge1 = dist1 >= pthr, ge2 = dist2 >= pthr;
    wire        inr1 = dist1 >= PMIN && dist1 <= PMAX, inr2 = dist2 >= PMIN && dist2 <= PMAX;
    wire        lng1 = dist1 > plong, lng2 = dist2 > plong;
    wire        acc1 = r_rise && (!have_last || ge1);
    wire        acc2 = !acc1 && r_rise2 && ge2;
    wire        accept = acc1 || acc2;
    wire [15:0] e_acc = acc1 ? r_e : r_e2;
    wire [15:0] dist = acc1 ? dist1 : dist2;
    wire        in_range = have_last && (acc1 ? inr1 : inr2);
    wire        is_long = acc1 ? lng1 : lng2;
    wire [1:0]  rej = {1'b0, r_rise && !acc1} + {1'b0, r_rise2 && !acc1 && !acc2};
    reg        a_v = 1'b0, a_two = 1'b0;
    reg [15:0] a_start = 16'd0, a_now = 16'd0;
    reg [7:0]  a_p = 8'd0;                          // period (or half a doubled one), samples
    reg [7:0]  a_dist = 8'd0;
    reg [H-1:0] a_h0 = {H{1'b0}}, a_h1 = {H{1'b0}}, a_h2 = {H{1'b0}};
    always @(posedge clk) begin
        a_v <= accept && in_range;
        a_two <= accept && in_range && is_long;
        a_p <= is_long ? dist[8:1] : dist[7:0];   // a missed edge: two words of half the length
        a_dist <= dist[7:0];
        a_start <= e_last;
        a_now <= r_now;
        if (r_rise || r_rise2) begin
            a_h0 <= h0;
            a_h1 <= h1;
            a_h2 <= h2;
        end
        n_rejected <= n_rejected + {30'd0, rej};
        if (accept) begin
            n_edges <= n_edges + 32'd1;
            have_last <= 1'b1;
            e_last <= e_acc;
        end
        if (a_two)                                  // a clock late: the decision above is the longest path
            n_long <= n_long + 32'd1;
    end

    // the average period: sum of the last 16 periods (thresholds one clock later), and its watchdog
    reg [15:0] pacc = 16'd24 << 4;                  // = average period in 1/16 samples
    reg [127:0] plast = {16{8'd24}};
    reg [7:0]  win_acc = 8'd0;                      // accepted edges in this window (256)
    reg [8:0]  win_rej = 9'd0;                      // rejected steps in this window (saturates)
    reg [7:0]  idle = 8'd0;                         // clocks since the last accepted edge (saturates)
    reg        restart = 1'b0;
    reg        clean = 1'b0;                        // the last full window had no restart
    always @(posedge clk) begin
        restart <= 1'b0;
        if (restart) begin
            pacc <= 16'd24 << 4;
            plast <= {16{8'd24}};
        end else if (a_v) begin
            pacc <= pacc - {8'd0, plast[127:120]} + {8'd0, a_dist};
            plast <= {plast[119:0], a_dist};
        end
        pthr <= {4'd0, pacc[15:4]} - {7'd0, pacc[15:7]};
        plong <= {4'd0, pacc[15:4]} + {5'd0, pacc[15:5]};
        period16 <= pacc[11:0];

        if (accept) idle <= 8'd0;
        else if (idle != 8'hFF) idle <= idle + 8'd1;
        if (accept) begin
            win_acc <= win_acc + 8'd1;
            if (win_acc == 8'hFF) begin            // end of a window of 256 accepted edges
                win_rej <= 9'd0;
                if (win_rej >= 9'd256) begin
                    restart <= 1'b1;
                    n_restart <= n_restart + 32'd1;
                    clean <= 1'b0;
                end else
                    clean <= 1'b1;
            end
        end
        if (!(accept && win_acc == 8'hFF) && win_rej < 9'h1FE)
            win_rej <= win_rej + {7'd0, rej};
        stable <= clean && idle != 8'hFF;
    end

    // stage B: P / 10 in 1/256 samples, age of the period's start in the snapshot
    reg        b_v = 1'b0, b_two = 1'b0;
    reg [15:0] b_base = 16'd0;
    reg [7:0]  b_p = 8'd0;
    reg [11:0] b_step = 12'd0;
    reg [11:0] b_start = 12'd0;
    reg [H-1:0] b_h0 = {H{1'b0}}, b_h1 = {H{1'b0}}, b_h2 = {H{1'b0}};
    always @(posedge clk) begin
        b_v <= a_v;
        b_two <= a_two;
        b_base <= a_now - a_start;
        b_p <= a_p;
        b_start <= a_start[11:0];
        b_step <= ({12'd0, a_p} * 20'd1638) >> 6; // P * 25.594 (P * 256 / 10), at most 3583
        if (a_v) begin
            b_h0 <= a_h0;
            b_h1 <= a_h1;
            b_h2 <= a_h2;
        end
    end

    // stage C1: start of each lane (phase / 32 of a bit) and k bits, in 1/256 samples
    reg        c1_v = 1'b0, c1_two = 1'b0;
    reg [15:0] c1_base = 16'd0, c1_base2 = 16'd0;   // ages of the start of the first and the second word
    reg [11:0] c1_ph [0:2];
    reg [11:0] c1_start = 12'd0, c1_start2 = 12'd0, c1_step = 12'd0;     // for wstart, wstep
    reg [14:0] c1_k [0:9];
    reg [H-1:0] c1_h0 = {H{1'b0}}, c1_h1 = {H{1'b0}}, c1_h2 = {H{1'b0}};
    integer l, k;
    always @(posedge clk) begin
        c1_v <= b_v;
        c1_two <= b_two;
        c1_base <= b_base;
        c1_start <= b_start;
        c1_start2 <= b_start + {4'd0, b_p};
        c1_step <= b_step;
        c1_base2 <= b_base - {8'd0, b_p};
        for (l = 0; l < 3; l = l + 1)
            c1_ph[l] <= ({12'd0, phase[5*l +: 5]} * {5'd0, b_step}) >> 5;
        for (k = 0; k < 10; k = k + 1)
            c1_k[k] <= k * b_step;
        if (b_v) begin
            c1_h0 <= b_h0;
            c1_h1 <= b_h1;
            c1_h2 <= b_h2;
        end
    end

    // stage C2: offset of every bit from the period's start, whole samples
    reg        c2_v = 1'b0, c2_two = 1'b0;
    reg [15:0] c2_base = 16'd0, c2_base2 = 16'd0;
    reg [7:0]  c2_off [0:29];
    reg [11:0] c2_start = 12'd0, c2_start2 = 12'd0, c2_step = 12'd0;
    reg [H-1:0] c2_h0 = {H{1'b0}}, c2_h1 = {H{1'b0}}, c2_h2 = {H{1'b0}};
    reg [16:0] pos8;
    always @(posedge clk) begin
        c2_v <= c1_v;
        c2_two <= c1_two;
        c2_base <= c1_base;
        c2_start <= c1_start;
        c2_start2 <= c1_start2;
        c2_step <= c1_step;
        c2_base2 <= c1_base2;
        for (l = 0; l < 3; l = l + 1)
            for (k = 0; k < 10; k = k + 1) begin
                pos8 = {5'd0, c1_ph[l]} + {2'd0, c1_k[k]} + 17'd128;
                c2_off[10*l + k] <= pos8[15:8];
            end
        if (c1_v) begin
            c2_h0 <= c1_h0;
            c2_h1 <= c1_h1;
            c2_h2 <= c1_h2;
        end
    end

    // stage C3: ages of the bits in the snapshot (the centre of their 5-sample window)
    reg        c_v = 1'b0, c_two = 1'b0;
    reg [6:0]  c_age [0:29];
    reg [6:0]  c_age2 [0:29];                       // the second word of a doubled period
    reg [11:0] c_start = 12'd0, c_start2 = 12'd0, c_step = 12'd0;
    reg [H-1:0] c_h0 = {H{1'b0}}, c_h1 = {H{1'b0}}, c_h2 = {H{1'b0}};
    reg [15:0] age;
    integer j;
    always @(posedge clk) begin
        c_v <= c2_v;
        c_two <= c2_two;
        c_start <= c2_start;
        c_start2 <= c2_start2;
        c_step <= c2_step;
        if (c2_v) begin
            c_h0 <= c2_h0;
            c_h1 <= c2_h1;
            c_h2 <= c2_h2;
        end
        for (j = 0; j < 30; j = j + 1) begin
            age = c2_base - {8'd0, c2_off[j]};
            c_age[j] <= (age > H - 3) ? H - 3 : (age < 2) ? 7'd2 : age[6:0];
            age = c2_base2 - {8'd0, c2_off[j]};
            c_age2[j] <= (age > H - 3) ? H - 3 : (age < 2) ? 7'd2 : age[6:0];
        end
    end

    // stage D1: the 5 samples around every bit. A doubled period reads its second word one clock later from a
    // held copy (two accepted edges are at least two clocks apart below 75 MHz; if not, the second word is lost).
    reg        p2 = 1'b0;                           // the second word is pending
    reg [6:0]  s_age2 [0:29];
    reg [11:0] s_start2 = 12'd0, s_step = 12'd0;
    reg [H-1:0] s_h0 = {H{1'b0}}, s_h1 = {H{1'b0}}, s_h2 = {H{1'b0}};
    always @(posedge clk) begin
        p2 <= c_v && c_two;
        if (c_v && c_two) begin
            s_start2 <= c_start2;
            s_step <= c_step;
            s_h0 <= c_h0;
            s_h1 <= c_h1;
            s_h2 <= c_h2;
            for (j = 0; j < 30; j = j + 1) s_age2[j] <= c_age2[j];
        end
    end
    wire          use2 = !c_v && p2;
    wire [H-1:0]  m_h0 = use2 ? s_h0 : c_h0;
    wire [H-1:0]  m_h1 = use2 ? s_h1 : c_h1;
    wire [H-1:0]  m_h2 = use2 ? s_h2 : c_h2;
    wire [149:0]  win;                              // 5 samples per bit, bit j at [5j +: 5]
    genvar gb;
    generate
        for (gb = 0; gb < 10; gb = gb + 1) begin : g_rd
            wire [6:0] a0 = use2 ? s_age2[gb] : c_age[gb];
            wire [6:0] a1 = use2 ? s_age2[10 + gb] : c_age[10 + gb];
            wire [6:0] a2 = use2 ? s_age2[20 + gb] : c_age[20 + gb];
            // constant indices into c_age (xsim 2025.1 read c_h0[j] instead of c_h0[c_age[j]] for a loop index j)
            assign win[5 * gb +: 5]        = m_h0[a0 - 7'd2 +: 5];
            assign win[5 * (10 + gb) +: 5] = m_h1[a1 - 7'd2 +: 5];
            assign win[5 * (20 + gb) +: 5] = m_h2[a2 - 7'd2 +: 5];
        end
    endgenerate
    reg         d1_v = 1'b0;
    reg [149:0] d1_win = 150'd0;
    reg [11:0]  d1_start = 12'd0, d1_step = 12'd0;
    always @(posedge clk) begin
        d1_v <= c_v || p2;
        d1_win <= win;
        d1_start <= use2 ? s_start2 : c_start;
        d1_step <= use2 ? s_step : c_step;
    end

    // stage D2: majority and certainty
    function [2:0] ones5(input [4:0] v);
        ones5 = {2'd0, v[0]} + {2'd0, v[1]} + {2'd0, v[2]} + {2'd0, v[3]} + {2'd0, v[4]};
    endfunction
    reg [2:0] n1;
    always @(posedge clk) begin
        ce <= d1_v;
        if (d1_v) begin
            wstart <= d1_start;
            wstep <= d1_step;
        end
        if (d1_v)
            for (j = 0; j < 30; j = j + 1) begin
                n1 = ones5(d1_win[5 * j +: 5]);
                word[j] <= n1 >= 3'd3;
                conf[2 * j +: 2] <= (n1 == 3'd0 || n1 == 3'd5) ? 2'd2 : (n1 == 3'd1 || n1 == 3'd4) ? 2'd1 : 2'd0;
            end
    end
endmodule

`default_nettype wire
