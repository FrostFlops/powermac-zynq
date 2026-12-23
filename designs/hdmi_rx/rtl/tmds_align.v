// Bit and word alignment of one TMDS lane. The ISERDES delivers 10-bit words at an arbitrary bit offset; this
// module tries every IDELAY tap (0..31, 78 ps each with a 200 MHz reference) and, for each tap, every bit offset
// 0..9 of the word stream at once, over WINDOW pixel clocks: per offset it counts control tokens and words that
// cannot appear on a link (TMDS_VALID). Each tap keeps its best offset (most tokens) and that offset's count of
// invalid words. A tap is good when it saw at least WINDOW/MIN_TOK_DIV tokens and no more invalid words than the
// best tap plus half of that (so on a clean link: none at all; on a noisy source, such as the VGA-to-HDMI
// converter of 2026-12-18 with about 0.8 % bit errors, the least bad taps), or than WINDOW / 2^FLOOR_LOG2 where that
// is more: a window of 63 lines can fall into the vertical blanking, which has fewer errors than the picture, and such a
// tap alone must not set the limit for the others. The longest run of good taps with one
// offset is the eye; its middle tap and that offset are used. Then word_out carries aligned words, and errors
// counts invalid ones. No tap with enough tokens: the sweep repeats. start restarts the sweep at any time.
// hold (the receiver's MMCM lost lock) freezes everything; afterwards an aligned lane keeps its tap (the MMCM
// comes back at the same phase) but measures the bit offset again over one window, because the ISERDES come out
// of their reset with the word boundary anywhere; a lane in the middle of a sweep measures its current tap again.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_align #(
    parameter integer WINDOW_LOG2 = 16,
    parameter integer MIN_TOK_DIV = 64,
    parameter integer SETTLE = 64,
    parameter integer FLOOR_LOG2 = 0                // 0: no such lower limit
) (
    input  wire        clk,                         // pixel clock, or the sampler's word clock
    input  wire        ce,                          // a new word (1 with the MMCM receiver)
    input  wire        start,                       // one-cycle pulse, or held: (re)start the sweep
    input  wire        hold,                        // freeze (clock not trustworthy)
    input  wire [9:0]  raw,                         // word from the ISERDES, bit 0 first on the wire
    output reg  [4:0]  tap = 5'd0,                  // IDELAY tap ...
    output reg         tap_ld = 1'b0,               // ... loaded on this pulse
    output reg  [9:0]  word_out = 10'd0,
    output reg         aligned = 1'b0,
    output reg  [4:0]  eye_tap = 5'd0,              // chosen tap
    output reg  [3:0]  eye_off = 4'd0,              // chosen bit offset
    output reg  [5:0]  eye_width = 6'd0,            // good taps in the chosen run
    output reg  [31:0] good_map = 32'd0,            // good taps of the last sweep
    output reg  [15:0] sweeps = 16'd0,              // sweeps done
    output reg  [31:0] errors = 32'd0               // invalid words since aligned (saturating)
);
`include "tmds_tables.vh"
    localparam [9:0] TOK0 = 10'b1101010100, TOK1 = 10'b0010101011, TOK2 = 10'b0101010100, TOK3 = 10'b1010101011;
    localparam integer W = WINDOW_LOG2 + 1;
    localparam [W-1:0] MIN_TOK = (1 << WINDOW_LOG2) / MIN_TOK_DIV;

    // Gearbox: the ten word positions in the last two words.
    reg [9:0] prev = 10'd0, cur = 10'd0;
    always @(posedge clk) if (ce) begin
        prev <= cur;
        cur  <= raw;
    end
    wire [19:0] s = {cur, prev};
    reg  [9:0]  is_tok = 10'd0, is_bad = 10'd0;
    integer k;
    always @(posedge clk) if (ce) begin
        for (k = 0; k < 10; k = k + 1) begin
            is_tok[k] <= (s[k +: 10] == TOK0) || (s[k +: 10] == TOK1) || (s[k +: 10] == TOK2) || (s[k +: 10] == TOK3);
            is_bad[k] <= !TMDS_VALID[s[k +: 10]];
        end
    end

    localparam [3:0] S_LOAD = 4'd0, S_SETTLE = 4'd1, S_MEAS = 4'd2, S_BEST = 4'd3, S_NEXT = 4'd4,
                     S_SCAN = 4'd5, S_APPLY = 4'd6, S_RUN = 4'd7, S_FAIL = 4'd8, S_MIN = 4'd9;
    reg [3:0]  st = S_LOAD;
    reg [W-1:0] tok_cnt [0:9];
    reg [W-1:0] bad_cnt [0:9];
    reg [W-1:0] win = {W{1'b0}};
    reg [3:0]  bk = 4'd0, best = 4'd0;
    reg [4:0]  t = 5'd0;
    reg [3:0]  off_of [0:31];
    reg [W-1:0] bad_of [0:31];
    reg [31:0] tok_ok = 32'd0;
    reg [W-1:0] min_bad = {W{1'b1}};
    localparam [W-1:0] FLOOR = (FLOOR_LOG2 == 0) ? 0 : ((1 << WINDOW_LOG2) >> FLOOR_LOG2);
    wire [W-1:0] thr_min = min_bad + (min_bad >> 1);
    wire [W-1:0] thr = (thr_min < FLOOR) ? FLOOR : thr_min;
    reg [5:0]  run_len = 6'd0, best_len = 6'd0;
    reg [4:0]  run_start = 5'd0, best_start = 5'd0;
    reg [3:0]  run_off = 4'd0, best_off = 4'd0;
    reg [5:0]  scan = 6'd0;
    reg [7:0]  wait_cnt = 8'd0;
    reg        held = 1'b0;
    reg        reoff = 1'b0;                        // this measurement only looks for the bit offset

    integer j;
    initial begin
        for (j = 0; j < 10; j = j + 1) begin
            tok_cnt[j] = {W{1'b0}};
            bad_cnt[j] = {W{1'b0}};
        end
        for (j = 0; j < 32; j = j + 1) begin
            off_of[j] = 4'd0;
            bad_of[j] = {W{1'b0}};
        end
    end

    always @(posedge clk) if (ce) begin
        tap_ld <= 1'b0;
        word_out <= s[eye_off +: 10];
        if (start) begin
            st <= S_LOAD;
            t <= 5'd0;
            aligned <= 1'b0;
            held <= 1'b0;
            reoff <= 1'b0;
        end else if (hold) begin
            held <= 1'b1;
        end else if (held) begin
            held <= 1'b0;
            wait_cnt <= 8'd0;
            if (st == S_RUN || reoff) begin
                tap <= eye_tap;
                tap_ld <= 1'b1;
                reoff <= 1'b1;
                st <= S_SETTLE;
            end else
                st <= S_LOAD;
        end else case (st)
            S_LOAD: begin
                tap <= t;
                tap_ld <= 1'b1;
                wait_cnt <= 8'd0;
                st <= S_SETTLE;
            end
            S_SETTLE: begin
                wait_cnt <= wait_cnt + 8'd1;
                if (wait_cnt == SETTLE - 1) begin
                    for (j = 0; j < 10; j = j + 1) begin
                        tok_cnt[j] <= {W{1'b0}};
                        bad_cnt[j] <= {W{1'b0}};
                    end
                    win <= {W{1'b0}};
                    st <= S_MEAS;
                end
            end
            S_MEAS: begin
                for (j = 0; j < 10; j = j + 1) begin
                    tok_cnt[j] <= tok_cnt[j] + is_tok[j];
                    bad_cnt[j] <= bad_cnt[j] + is_bad[j];
                end
                win <= win + 1'b1;
                if (win == (1 << WINDOW_LOG2) - 1) begin
                    bk <= 4'd1;
                    best <= 4'd0;
                    st <= S_BEST;
                end
            end
            S_BEST: begin                           // argmax of the token counts, one offset per clock
                if (tok_cnt[bk] > tok_cnt[best])
                    best <= bk;
                if (bk == 4'd9) begin
                    if (reoff) begin                // offset search after a loss of lock: back to work
                        eye_off <= (tok_cnt[bk] > tok_cnt[best]) ? bk : best;
                        reoff <= 1'b0;
                        wait_cnt <= 8'd0;
                        st <= S_RUN;
                    end else
                        st <= S_NEXT;
                end else
                    bk <= bk + 4'd1;
            end
            S_NEXT: begin
                tok_ok[t] <= (tok_cnt[best] >= MIN_TOK);
                bad_of[t] <= bad_cnt[best];
                off_of[t] <= best;
                if (t == 5'd31) begin
                    scan <= 6'd0;
                    min_bad <= {W{1'b1}};
                    st <= S_MIN;
                end else begin
                    t <= t + 5'd1;
                    st <= S_LOAD;
                end
            end
            S_MIN: begin                            // fewest invalid words among the taps with enough tokens
                if (scan == 6'd32) begin
                    scan <= 6'd0;
                    run_len <= 6'd0;
                    best_len <= 6'd0;
                    st <= S_SCAN;
                end else begin
                    if (tok_ok[scan[4:0]] && bad_of[scan[4:0]] < min_bad)
                        min_bad <= bad_of[scan[4:0]];
                    scan <= scan + 6'd1;
                end
            end
            S_SCAN: begin                           // longest run of good taps with one offset
                if (scan == 6'd32) begin
                    sweeps <= sweeps + 16'd1;
                    if (best_len == 6'd0)
                        st <= S_FAIL;
                    else begin
                        eye_tap <= best_start + best_len[5:1];
                        eye_off <= best_off;
                        eye_width <= best_len;
                        st <= S_APPLY;
                    end
                end else begin
                    good_map[scan[4:0]] <= tok_ok[scan[4:0]] && (bad_of[scan[4:0]] <= thr);
                    if (tok_ok[scan[4:0]] && (bad_of[scan[4:0]] <= thr)) begin
                        if (run_len != 6'd0 && off_of[scan[4:0]] == run_off) begin
                            run_len <= run_len + 6'd1;
                            if (run_len + 6'd1 > best_len) begin
                                best_len <= run_len + 6'd1;
                                best_start <= run_start;
                                best_off <= run_off;
                            end
                        end else begin
                            run_len <= 6'd1;
                            run_start <= scan[4:0];
                            run_off <= off_of[scan[4:0]];
                            if (best_len == 6'd0) begin
                                best_len <= 6'd1;
                                best_start <= scan[4:0];
                                best_off <= off_of[scan[4:0]];
                            end
                        end
                    end else
                        run_len <= 6'd0;
                    scan <= scan + 6'd1;
                end
            end
            S_APPLY: begin
                tap <= eye_tap;
                tap_ld <= 1'b1;
                errors <= 32'd0;
                wait_cnt <= 8'd0;
                st <= S_RUN;
            end
            S_RUN: begin
                if (wait_cnt != SETTLE - 1)
                    wait_cnt <= wait_cnt + 8'd1;
                else begin
                    aligned <= 1'b1;
                    if (is_bad[eye_off] && errors != 32'hFFFFFFFF)
                        errors <= errors + 32'd1;
                end
            end
            default: begin                          // S_FAIL: sweep again
                t <= 5'd0;
                st <= S_LOAD;
            end
        endcase
    end
endmodule

`default_nettype wire
