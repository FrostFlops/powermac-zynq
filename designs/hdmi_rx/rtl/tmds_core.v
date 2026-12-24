// The logic part of the TMDS receiver, without primitives (simulated by sim/tb_tmds_core.v): per lane
// tmds_align (IDELAY tap and bit offset) and tmds_decode, then a deskew that delays the lanes so that their de
// edges meet the latest lane (0..7 pixels). The skews are measured once per line from the rising edges of de,
// against lane 1 (green, never the sync lane), at lines of the picture only (DE_MIN); a new skew counts when it is
// within +-3 pixels and the same in two lines, until then a lane keeps the one it had (0 at first, and for a lane that
// cannot be decoded). de comes from the lanes
// that read their control tokens (a broken lane, lane 0 of the converter of 2026-12-18, drops out), knows HDMI data
// islands and guard bands, and goes through a run filter, so that word errors do not cut the picture into pieces.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_core #(
    parameter integer WINDOW_LOG2 = 16,
    // de only changes after DE_FILT pixels in a row agree, and every other output is delayed to match: on a noisy
    // source a corrupted control token in the blanking would otherwise read as a pixel and cut
    // the line and frame detection to pieces (converter of 2026-12-18: 11 to 28 % wrong words per lane)
    parameter integer DE_FILT = 8,
    // CORRECT = 1: tmds_list corrects words by the certainties of their bits (conf) and the running disparity;
    // 22 words more delay on every lane. 0: conf is not used.
    parameter integer CORRECT = 0,
    parameter integer FLOOR_LOG2 = 0,               // see tmds_align
    parameter integer DE_MIN = 0                    // de shorter than this many words is no picture (0: no such rule),
                                                    // and tells nothing about the skew of the lanes
) (
    input  wire        clk,                         // pixel clock, or the sampler's word clock
    input  wire        ce,                          // a new word on raw (1 with the MMCM receiver)
    output reg         ce_o = 1'b0,                 // the outputs below are new
    input  wire        start,                       // (re)start the alignment of all lanes
    input  wire        hold,                        // freeze the alignment (receiver MMCM not locked)
    input  wire [29:0] raw,                         // ISERDES words, lane 0 in the low bits
    input  wire [119:0] conf,                       // certainty of every raw bit (0 .. 15), with CORRECT
    output wire [95:0] fixes,                       // words corrected per lane (32 bits each)
    output wire [14:0] tap,                         // IDELAY taps, 5 bits per lane
    output wire [2:0]  tap_ld,
    output wire [2:0]  aligned,
    output wire [14:0] eye_tap,
    output wire [11:0] eye_off,
    output wire [17:0] eye_width,
    output wire [95:0] good_map,
    output wire [47:0] sweeps,
    output wire [95:0] errors,
    output reg  [7:0]  skew0 = 8'd0,                // de of lane 0 / 2 rises this many pixels after lane 1
    output reg  [7:0]  skew2 = 8'd0,
    output reg         de = 1'b0,                   // video (trusted lanes, HDMI periods, run filter)
    output reg         hs = 1'b0,                   // c0 of lane 0
    output reg         vs = 1'b0,                   // c1 of lane 0
    output reg  [7:0]  red = 8'd0,                  // lane 2
    output reg  [7:0]  green = 8'd0,                // lane 1
    output reg  [7:0]  blue = 8'd0,                 // lane 0
    output reg  [2:0]  lane_de = 3'b000,            // de of each lane after deskew
    output reg  [2:0]  lane_valid = 3'b000          // valid TMDS word on each lane after deskew
);
`include "tmds_tables.vh"
    wire [9:0] aw [0:2];
    wire [2:0] d_de, d_valid;
    wire [1:0] d_ctl [0:2];
    wire [7:0] d_data [0:2];
    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_lane
            tmds_align #(.WINDOW_LOG2(WINDOW_LOG2), .FLOOR_LOG2(FLOOR_LOG2)) u_align (
                .clk(clk), .ce(ce), .start(start), .hold(hold), .raw(raw[10*g +: 10]), .tap(tap[5*g +: 5]),
                .tap_ld(tap_ld[g]),
                .word_out(aw[g]), .aligned(aligned[g]), .eye_tap(eye_tap[5*g +: 5]), .eye_off(eye_off[4*g +: 4]),
                .eye_width(eye_width[6*g +: 6]), .good_map(good_map[32*g +: 32]), .sweeps(sweeps[16*g +: 16]),
                .errors(errors[32*g +: 32])
            );
            wire [9:0] dw;
            if (CORRECT) begin : g_fix
                // the certainties go through the same gearbox as the bits (tmds_align: word_out from the last two
                // words at the chosen bit offset, registered on the same ce)
                reg [39:0] cprev = 40'd0, ccur = 40'd0, cw = 40'd0;
                wire [79:0] cs = {ccur, cprev};
                always @(posedge clk) if (ce) begin
                    cprev <= ccur;
                    ccur  <= conf[40*g +: 40];
                    cw    <= cs[4 * eye_off[4*g +: 4] +: 40];
                end
                wire [9:0] fw;
                wire       fixed;
                tmds_list u_list (.clk(clk), .ce(ce), .w_i(aw[g]), .mag_i(cw), .w_o(fw), .changed(fixed));
                reg [31:0] nfix = 32'd0;
                always @(posedge clk) if (ce && fixed && nfix != 32'hFFFFFFFF) nfix <= nfix + 32'd1;
                assign dw = fw;
                assign fixes[32*g +: 32] = nfix;
            end else begin : g_nofix
                assign dw = aw[g];
                assign fixes[32*g +: 32] = 32'd0;
            end
            tmds_decode u_dec (
                .clk(clk), .ce(ce), .word(dw), .de(d_de[g]), .ctl(d_ctl[g]), .data(d_data[g]), .valid(d_valid[g])
            );
        end
    endgenerate

    reg [7:0] tick = 8'd0, r0 = 8'd0, r1 = 8'd0, r2 = 8'd0;
    reg [2:0] de_q = 3'b000;
    reg [2:0] dly0 = 3'd0, dly1 = 3'd0, dly2 = 3'd0;
    wire signed [8:0] s0 = $signed({skew0[7], skew0});
    wire signed [8:0] s2 = $signed({skew2[7], skew2});
    reg  [7:0] p0 = 8'd0, p2 = 8'd0;                 // the skews of the line before
    wire ok0 = (s0 >= -9'sd3) && (s0 <= 9'sd3) && (skew0 == p0);
    wire ok2 = (s2 >= -9'sd3) && (s2 <= 9'sd3) && (skew2 == p2);
    reg  signed [8:0] u0 = 9'sd0, u2 = 9'sd0;       // in use
    reg  [7:0] run1 = 8'd0;                         // words since lane 1 left the blanking, up to 255
    // the latest lane: lane 1 is at 0
    wire signed [8:0] smax = (u0 > u2) ? ((u0 > 0) ? u0 : 9'sd0) : ((u2 > 0) ? u2 : 9'sd0);
    function [2:0] clamp7(input signed [8:0] x);
        clamp7 = (x < 0) ? 3'd0 : (x > 7) ? 3'd7 : x[2:0];
    endfunction
    always @(posedge clk) if (ce) begin
        tick <= tick + 8'd1;
        de_q <= d_de;
        if (d_de[0] && !de_q[0]) r0 <= tick;
        if (d_de[1] && !de_q[1]) r1 <= tick;
        if (d_de[2] && !de_q[2]) r2 <= tick;
        run1 <= !d_de[1] ? 8'd0 : (run1 == 8'd255) ? run1 : run1 + 8'd1;
        // End of a line of lane 1: the others have risen by now. Data islands do not count: a cable that destroys the
        // last token of their preamble on one lane has it seem a word early there. Learned from the islands of the last
        // two blank lines, that put red one pixel late in line 0 of every fourth frame (2026-12-23).
        if (!d_de[1] && de_q[1] && run1 >= DE_MIN) begin
            skew0 <= r0 - r1;
            skew2 <= r2 - r1;
            p0 <= skew0;
            p2 <= skew2;
        end
        if (ok0) u0 <= s0;
        if (ok2) u2 <= s2;
        dly0 <= clamp7(smax - u0);
        dly1 <= clamp7(smax);
        dly2 <= clamp7(smax - u2);
    end

    reg [11:0] pipe0 [0:7];                         // {valid, de, c1, c0, data}
    reg [11:0] pipe1 [0:7];
    reg [11:0] pipe2 [0:7];
    integer i;
    initial begin
        for (i = 0; i < 8; i = i + 1) begin
            pipe0[i] = 12'd0;
            pipe1[i] = 12'd0;
            pipe2[i] = 12'd0;
        end
    end
    always @(posedge clk) if (ce) begin
        pipe0[0] <= {d_valid[0], d_de[0], d_ctl[0], d_data[0]};
        pipe1[0] <= {d_valid[1], d_de[1], d_ctl[1], d_data[1]};
        pipe2[0] <= {d_valid[2], d_de[2], d_ctl[2], d_data[2]};
        for (i = 1; i < 8; i = i + 1) begin
            pipe0[i] <= pipe0[i - 1];
            pipe1[i] <= pipe1[i - 1];
            pipe2[i] <= pipe2[i - 1];
        end
    end
    wire [11:0] o0 = pipe0[dly0], o1 = pipe1[dly1], o2 = pipe2[dly2];
    // de of the trusted lanes, HDMI periods (below), then the run filter (de follows the window that ends
    // DE_FILT + 1 clocks before the output);
    // everything else goes through DE_FILT pipeline stages plus the output register
    // A word is video only if no trusted lane shows a control token, so in blanking one trusted lane that reads its
    // token is enough (token errors on the others). A lane is trusted while it shows a token in more than half of
    // the words where at least two lanes do (an up/down count); a lane that cannot be decoded (random words: 4 of
    // 1024 look like tokens; the converter of 2026-12-18's lane 0) drops out by itself, and comes back once it
    // reads tokens again. With no lane trusted, the majority decides.
    reg  [5:0] tr0 = 6'd63, tr1 = 6'd63, tr2 = 6'd63;
    wire t0 = tr0[5], t1 = tr1[5], t2 = tr2[5];
    wire blank2 = (!o0[10] && !o1[10]) || (!o0[10] && !o2[10]) || (!o1[10] && !o2[10]);
    wire de_maj = (o0[10] & o1[10]) | (o0[10] & o2[10]) | (o1[10] & o2[10]);
    wire de_all = (t0 || t1 || t2) ? ((o0[10] || !t0) && (o1[10] || !t1) && (o2[10] || !t2)) : de_maj;
    always @(posedge clk) if (ce && blank2) begin
        if (!o0[10]) begin if (tr0 != 6'd63) tr0 <= tr0 + 6'd1; end else if (tr0 != 6'd0) tr0 <= tr0 - 6'd1;
        if (!o1[10]) begin if (tr1 != 6'd63) tr1 <= tr1 + 6'd1; end else if (tr1 != 6'd0) tr1 <= tr1 - 6'd1;
        if (!o2[10]) begin if (tr2 != 6'd63) tr2 <= tr2 + 6'd1; end else if (tr2 != 6'd0) tr2 <= tr2 - 6'd1;
    end
    // HDMI: a control period that ends with a preamble (CTL0 = 1: c0 of lane 1) is followed by a data island
    // (CTL2 = 1 as well: c0 of lane 2; no video, de = 0 up to the next control period) or by video after two
    // guard-band words. Without a preamble (DVI) every word that is not a token is video. Decided at the first
    // non-token word after at least 4 tokens, from the c0 bits of the last 8 tokens (majority: single token errors
    // do not matter; on lane 2 two of the eight are enough: a cable that destroys the end of the preamble left three
    // before an island, and before the picture there is none); shorter breaks inside a period keep the decision. c1 is not used (the converter of
    // 2026-12-18 reads c1 = 1 on lanes 1 and 2 in most of its blanking).
    function [3:0] pop8(input [7:0] v);
        integer n;
        begin
            pop8 = 4'd0;
            for (n = 0; n < 8; n = n + 1) pop8 = pop8 + v[n];
        end
    endfunction
    reg  [7:0] pre1 = 8'd0, pre2 = 8'd0;            // c0 of lanes 1 and 2 in the last 8 tokens
    reg  [3:0] ctl_run = 4'd0;                      // tokens in a row (saturates)
    reg  [1:0] mode = 2'd0;                         // 0 video (DVI), 1 video after a preamble, 2 data island
    reg  [1:0] pcnt = 2'd0;                         // words since the period began (saturates at 3)
    wire new_pre = pop8(pre1) >= 4'd4;
    wire new_isl = new_pre && pop8(pre2) >= 4'd2;
    wire decide  = de_all && ctl_run >= 4'd4;
    wire de_m    = de_all && (decide ? !new_pre : (mode == 2'd0 || (mode == 2'd1 && pcnt >= 2'd2)));
    always @(posedge clk) if (ce) begin
        if (!de_all) begin
            pre1 <= {pre1[6:0], o1[8]};
            pre2 <= {pre2[6:0], o2[8]};
            if (ctl_run != 4'd15) ctl_run <= ctl_run + 4'd1;
        end else begin
            if (decide) begin
                mode <= new_isl ? 2'd2 : new_pre ? 2'd1 : 2'd0;
                pcnt <= 2'd1;
            end else if (pcnt != 2'd3)
                pcnt <= pcnt + 2'd1;
            ctl_run <= 4'd0;
        end
    end
    reg  [DE_FILT-1:0] de_hist = {DE_FILT{1'b0}};
    reg                de_f = 1'b0;
    // {lane_valid, lane_de, hs, vs, blue, green, red}
    reg  [33:0] f_word = 34'd0;
    reg         f_de = 1'b0;
    reg  [33:0] dpipe [0:DE_FILT-1];
    integer q;
    initial for (q = 0; q < DE_FILT; q = q + 1) dpipe[q] = 34'd0;
    always @(posedge clk) if (ce) begin
        de_hist <= {de_hist[DE_FILT-2:0], de_m};
        if ({de_hist[DE_FILT-2:0], de_m} == {DE_FILT{1'b1}})
            de_f <= 1'b1;
        else if ({de_hist[DE_FILT-2:0], de_m} == {DE_FILT{1'b0}})
            de_f <= 1'b0;
        dpipe[0] <= {o2[11], o1[11], o0[11], o2[10], o1[10], o0[10], o0[8], o0[9], o0[7:0], o1[7:0], o2[7:0]};
        for (q = 1; q < DE_FILT; q = q + 1)
            dpipe[q] <= dpipe[q - 1];
        {f_word, f_de} <= {dpipe[DE_FILT-1], de_f};
    end

    // A picture is long, a data island is not (36 words, up to 44 where a cable has destroyed the end of its preamble,
    // and then the preamble does not tell either): everything is delayed by DE_MIN words, and a stretch of de that
    // is over by the time it comes out is left out.
    generate
        if (DE_MIN == 0) begin : g_nomin
            always @* {lane_valid, lane_de, hs, vs, blue, green, red, de} = {f_word, f_de};
        end else begin : g_min
            (* shreg_extract = "yes" *) reg [34:0] late [0:DE_MIN-1];
            integer m;
            initial for (m = 0; m < DE_MIN; m = m + 1) late[m] = 35'd0;
            reg  [7:0] run = 8'd0;                  // words of de so far, up to DE_MIN
            reg        was = 1'b0, long = 1'b0;
            wire       now = late[DE_MIN-1][0];
            wire       keep = was ? long : run == DE_MIN;
            always @(posedge clk) if (ce) begin
                late[0] <= {f_word, f_de};
                for (m = 1; m < DE_MIN; m = m + 1) late[m] <= late[m - 1];
                run  <= !f_de ? 8'd0 : run == DE_MIN ? run : run + 8'd1;
                was  <= now;
                long <= now && keep;
                {lane_valid, lane_de, hs, vs, blue, green, red} <= late[DE_MIN-1][34:1];
                de   <= now && keep;
            end
        end
    endgenerate
    always @(posedge clk) ce_o <= ce;
endmodule

`default_nettype wire
