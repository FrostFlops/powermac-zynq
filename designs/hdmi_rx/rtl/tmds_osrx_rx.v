// Oversampling TMDS receiver: tmds_osrx (on the 150 MHz word clock of tmds_sampler2) cuts the sample stream into
// words, a small FIFO takes them to a slower clock (pclk, from the same MMCM; at most one word per pclk cycle, so
// pclk must be faster than the source's pixel clock), tmds_eq and tmds_net take the echoes of the cable out (where
// tmds_eq_auto finds that it helps; eq_off = 1: never), and tmds_core aligns (phase and bit offset per lane), decodes and deskews there with a clock enable per word. The core's phases go back to the front end (a slowly changing
// setting; the aligner waits 64 words after every change, longer than the latency of front end and FIFO). While
// the front end is not stable (its clock disturbed, see tmds_osrx) the core holds, and finds the word boundary
// again afterwards.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_osrx_rx #(
    parameter integer DE_MIN = 56,                  // see tmds_core
    parameter integer WINDOW_LOG2 = 16,
    parameter integer CORRECT = 1                   // tmds_core: correct words (tmds_list)
) (
    input  wire        clk,                         // 150 MHz word clock
    input  wire [15:0] q_clk,                       // samples of the four pairs, bit 15 = oldest
    input  wire [15:0] q_d0,
    input  wire [15:0] q_d1,
    input  wire [15:0] q_d2,
    output wire [31:0] n_edges,                     // clk domain: accepted clock edges
    output wire [31:0] n_rejected,                  // rising steps thrown away
    output wire [31:0] n_long,                      // periods that gave two words
    output wire [31:0] n_restart,                   // restarts of the average period
    output wire [11:0] period16,                    // average period, 1/16 samples
    output wire        stable,                      // clk domain, see tmds_osrx
    output reg  [31:0] n_over = 32'd0,              // words lost because the FIFO was full
    input  wire        pclk,                        // the core's clock: half of clk, same MMCM
    input  wire        start,                       // pclk domain, as tmds_core
    input  wire        hold,                        // in addition to the front end's own
    input  wire        eq_off,                      // 1: pass the received bits, no tmds_eq / tmds_net; quasi-static
    output wire [2:0]  eq_on,                       // lanes that use them
    output wire        pce,                         // pixel strobe for everything below
    output wire        de,
    output wire        hs,
    output wire        vs,
    output wire [7:0]  red,
    output wire [7:0]  green,
    output wire [7:0]  blue,
    output wire [2:0]  lane_de,
    output wire [2:0]  lane_valid,
    output wire [2:0]  aligned,
    output wire [14:0] eye_tap,                     // phases, 5 bits per lane
    output wire [11:0] eye_off,
    output wire [17:0] eye_width,
    output wire [95:0] good_map,
    output wire [47:0] sweeps,
    output wire [95:0] errors,
    output wire [7:0]  skew0,
    output wire [7:0]  skew2,
    output wire [95:0] fixes                        // words corrected per lane
);
    wire [14:0] phase;
    wire [29:0] word;
    wire [59:0] wconf;
    wire        wce;
    wire [7:0]  wcnt;
    wire [11:0] wstart, wstep, rstart, rstep;
    tmds_osrx u_fe (
        .clk(clk), .q_clk(q_clk), .q_d0(q_d0), .q_d1(q_d1), .q_d2(q_d2), .phase(phase), .word(word), .conf(wconf),
        .ce(wce), .wcnt(wcnt), .wstart(wstart), .wstep(wstep),
        .n_edges(n_edges), .n_rejected(n_rejected), .n_long(n_long), .n_restart(n_restart), .period16(period16),
        .stable(stable)
    );
    (* ASYNC_REG = "TRUE" *) reg st1 = 1'b0;     // clk and pclk come from one MMCM; two stages all the same
    (* ASYNC_REG = "TRUE" *) reg st2 = 1'b0;
    always @(posedge pclk) begin st1 <= stable; st2 <= st1; end
    wire full, empty;
    wire [29:0] raw;
    wire [59:0] rconf;
    async_fifo #(.WIDTH(114), .AW(4)) u_fifo (
        .wclk(clk), .wr_en(wce), .din({wstep, wstart, wconf, word}), .full(full), .wr_count(),
        .rclk(pclk), .rd_en(1'b1), .dout({rstep, rstart, rconf, raw}), .empty(empty), .rd_count()
    );
    always @(posedge clk) if (wce && full) n_over <= n_over + 32'd1;
    reg rce = 1'b0;                                 // raw holds a new word
    always @(posedge pclk) rce <= !empty;
    // tmds_eq for every bit, then tmds_net for the two least certain bits of each word; the received words go
    // along for the lanes that do without
    localparam integer PASSES = 1;
    wire [29:0]  q_word, q_rx, word_rx, word_eq, eraw;
    wire [59:0]  q_rconf;
    wire [119:0] q_mag, econf;
    wire [23:0]  q_pos;
    wire [2:0]   eoff, lce;
    wire         resweep, qce, ece;
    tmds_eq #(.SIDE(24)) u_eq (.clk(pclk), .ce(rce), .word(raw), .conf(rconf), .side({rstep, rstart}),
                               .word_rx(q_rx), .conf_rx(q_rconf), .word_eq(q_word), .mag_eq(q_mag), .side_o(q_pos),
                               .ce_o(qce));
    genvar l, n, k;
    generate
        for (l = 0; l < 3; l = l + 1) begin : g_lane
            wire        v [0:PASSES];
            wire [9:0]  w [0:PASSES];
            wire [39:0] m [0:PASSES];
            wire [23:0] p [0:PASSES];
            wire [29:0] r [0:PASSES];
            assign v[0] = qce;
            assign w[0] = q_word[10 * l +: 10];
            assign m[0] = q_mag[40 * l +: 40];
            assign p[0] = q_pos;
            assign r[0] = {q_rconf[20 * l +: 20], q_rx[10 * l +: 10]};
            for (n = 0; n < PASSES; n = n + 1) begin : g_pass
                tmds_net #(.PASS(n), .SIDE(30)) u_net (
                    .clk2(clk), .q((l == 0) ? q_d0 : (l == 1) ? q_d1 : q_d2), .wcnt(wcnt), .clk(pclk),
                    .phase(phase[5 * l +: 5]), .ce_i(v[n]), .word_i(w[n]), .mag_i(m[n]), .start_i(p[n][11:0]),
                    .step_i(p[n][23:12]), .side_i(r[n]), .ce_o(v[n + 1]), .word_o(w[n + 1]), .mag_o(m[n + 1]),
                    .start_o(p[n + 1][11:0]), .step_o(p[n + 1][23:12]), .side_o(r[n + 1])
                );
            end
            assign lce[l] = v[PASSES];
            assign word_eq[10 * l +: 10] = w[PASSES];
            assign word_rx[10 * l +: 10] = r[PASSES][9:0];
            assign eraw[10 * l +: 10] = eoff[l] ? word_rx[10 * l +: 10] : word_eq[10 * l +: 10];
            for (k = 0; k < 10; k = k + 1) begin : g_c
                // 3, 4, 5 samples of 5 agree: certainty 2, 5, 15 on the scale of tmds_eq
                wire [1:0] c = r[PASSES][10 + 2 * k +: 2];
                assign econf[4 * (10 * l + k) +: 4] = !eoff[l] ? m[PASSES][4 * k +: 4] :
                                                      c[1] ? 4'd15 : c[0] ? 4'd5 : 4'd2;
            end
        end
    endgenerate
    assign ece = lce[0];
    tmds_eq_auto #(.WINDOW_LOG2(WINDOW_LOG2)) u_auto (
        .clk(pclk), .ce(ece), .off_all(eq_off), .hold(hold || !st2), .period16(period16), .word_rx(word_rx),
        .word_eq(word_eq), .aligned(aligned), .eye_off(eye_off), .start(start), .off(eoff),
        .resweep(resweep)
    );
    assign eq_on = ~eoff;
    wire [2:0] tap_ld;
    // phases with up to 1/256 invalid words count as good: behind tmds_net the good ones have 0.1 to 0.35 % in the
    // picture and next to none in the blanking
    tmds_core #(.WINDOW_LOG2(WINDOW_LOG2), .CORRECT(CORRECT), .FLOOR_LOG2(7), .DE_MIN(DE_MIN)) u_core (
        .clk(pclk), .ce(ece), .ce_o(pce), .start(start || resweep), .hold(hold || !st2), .raw(eraw), .conf(econf),
        .fixes(fixes),
        .tap(phase), .tap_ld(tap_ld),
        .aligned(aligned), .eye_tap(eye_tap), .eye_off(eye_off), .eye_width(eye_width), .good_map(good_map),
        .sweeps(sweeps), .errors(errors), .skew0(skew0), .skew2(skew2), .de(de), .hs(hs), .vs(vs),
        .red(red), .green(green), .blue(blue), .lane_de(lane_de), .lane_valid(lane_valid)
    );
endmodule

`default_nettype wire
