// The bit decisions behind tmds_osrx against their model gen_tmds_eq.py, on samples of a real capture with the cable's
// echo: tmds_osrx, tmds_eq and tmds_net inside a tmds_osrx_rx (samples in, every bit and certainty of
// VEC_N words per lane out, phases forced), tmds_list alone on VEC_L aligned words with random gaps, and tmds_eq_auto,
// which must be off at another clock, on with the echo, and off when told. The first 20 words are not compared: their
// history lies before the start of the vectors. A module of tb_osrx, which waits for done and checks the counts.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps

module tb_tmds_eq (
    input  wire       clk2,                         // 150 MHz
    input  wire       clk,                          // 75 MHz
    output reg        done = 1'b0,
    output reg [31:0] missing = 32'd0,              // words of the vectors that were not compared
    output reg [31:0] bad = 32'd0,
    output reg [31:0] list_missing = 32'd0,
    output reg [31:0] list_bad = 32'd0,
    output reg [8:0]  auto_on = 9'h1FF              // tmds_eq_auto: lanes on at another clock, with the echo, forced off
);
    `include "tmds_eq_vec.vh"
    `include "tmds_tables.vh"
    `include "tmds_eq_tables.vh"
    localparam integer FROM = 20, TO = VEC_N - 4;
    reg [63:0]  sam [0:VEC_Q-1];
    reg [163:0] vec [0:VEC_N-1];                    // {start, lane 0 {word, certainties}, lane 1, lane 2}
    initial $readmemh("tmds_eq_samples.mem", sam);
    initial $readmemh("tmds_eq_vec.mem", vec);

    // ---- samples to certainties ----
    integer wi = 0;
    reg [15:0] q_clk = 16'd0, q_d0 = 16'd0, q_d1 = 16'd0, q_d2 = 16'd0;
    integer turn = 0;                               // the samples are played over and over; compared the first time
    always @(posedge clk2) begin
        {q_clk, q_d0, q_d1, q_d2} <= sam[wi];
        wi <= (wi == VEC_Q - 1) ? 0 : wi + 1;
        if (wi == VEC_Q - 1) turn <= turn + 1;
    end
    tmds_osrx_rx #(.WINDOW_LOG2(10)) dut (
        .clk(clk2), .q_clk(q_clk), .q_d0(q_d0), .q_d1(q_d1), .q_d2(q_d2), .n_edges(), .n_rejected(), .n_long(),
        .n_restart(), .period16(), .stable(), .n_over(), .pclk(clk), .start(1'b0), .hold(1'b1), .eq_off(1'b0), .eq_on(),
        .pce(), .de(), .hs(), .vs(), .red(), .green(), .blue(), .lane_de(), .lane_valid(), .aligned(), .eye_tap(),
        .eye_off(), .eye_width(), .good_map(), .sweeps(), .errors(), .skew0(), .skew2(), .fixes()
    );
    initial force dut.phase = VEC_PHASE;
    wire [11:0] st = dut.g_lane[0].g_pass[0].u_net.start_o;
    wire [149:0] got = {dut.g_lane[0].g_pass[0].u_net.word_o, dut.g_lane[0].g_pass[0].u_net.mag_o,
                        dut.g_lane[1].g_pass[0].u_net.word_o, dut.g_lane[1].g_pass[0].u_net.mag_o,
                        dut.g_lane[2].g_pass[0].u_net.word_o, dut.g_lane[2].g_pass[0].u_net.mag_o};
    integer m = -1, compared = 0, shown = 0;        // m: the next word of the vectors
    localparam [11:0] BASE = 12'd16;                // the design's number of the first sample: q_* is one clock late
    reg [149:0] want;
    always @(posedge clk) if (dut.ece && !done) begin
        // not from the first word: while the average period settles, a period can give two words
        if (m < 0 && st == vec[FROM][161:150] + BASE) m = FROM;
        if (m >= 0 && m < VEC_N) begin
            want = vec[m][149:0];
            if (m >= FROM && m < TO) begin
                compared = compared + 1;
                if (got !== want || st !== ((vec[m][161:150] + BASE) & 12'hFFF)) begin
                    bad = bad + 1;
                    shown = shown + 1;
                    if (shown <= 6)
                        $display("tmds_net word %0d start %0d: got %h, expected %h start %0d", m, st, got, want,
                                 vec[m][161:150] + BASE);
                end
            end
            m = m + 1;
        end
    end
    // ---- tmds_list ----
    reg [59:0] lv [0:VEC_L-1];                      // {result, certainties, word}
    initial $readmemh("tmds_list_vec.mem", lv);
    reg        lce = 1'b0;
    reg [9:0]  lw = 10'b1101010100;
    reg [39:0] lm = 40'hFFFFFFFFFF;
    wire [9:0] lo;
    localparam integer LAT = 22;                    // words from w_i to w_o
    tmds_list u_list (.clk(clk), .ce(lce), .w_i(lw), .mag_i(lm), .w_o(lo), .changed());
    integer li, ln, list_compared = 0;
    initial begin
        for (li = 0; li < 60 + VEC_L; li = li + 1) begin
            @(negedge clk);
            lce = 1'b1;
            if (li >= 60) {lm, lw} = lv[li - 60][49:0];
            @(posedge clk); #1;
            ln = li - 60 - (LAT - 1);
            if (ln >= 40 && ln < VEC_L - 30) begin
                list_compared = list_compared + 1;
                if (lo !== lv[ln][59:50]) begin
                    list_bad = list_bad + 1;
                    if (list_bad <= 5)
                        $display("tmds_list word %0d: got %b, expected %b (in %b)", ln, lo, lv[ln][59:50], lv[ln][9:0]);
                end
            end
            @(negedge clk);
            lce = 1'b0;
            repeat ({$random} % 2) @(negedge clk);
        end
    end

    // ---- tmds_eq_auto on the received and the decided words ----
    reg         off_all = 1'b0;
    reg  [11:0] period = 12'd600;
    reg  [11:0] eye_off = 12'd0;                    // the word boundary of each lane: fewest invalid words
    wire [2:0]  auto_off;
    // not the words around the seam, where the samples start over: they are wrong with and without the canceller
    wire seam = wi < 180;                           // 3 per word: the delay of the words and what they look back on
    tmds_eq_auto #(.WINDOW_LOG2(10)) sw (
        .clk(clk), .ce(dut.ece && !seam), .off_all(off_all), .start(1'b0), .resweep(), .hold(1'b0), .period16(period),
        .word_rx(dut.word_rx), .word_eq(dut.word_eq), .aligned(3'b111), .eye_off(eye_off), .off(auto_off)
    );
    integer a, b, c, inv, least;
    reg [19:0] two;
    initial begin
        #1;
        for (a = 0; a < 3; a = a + 1) begin
            least = VEC_N;
            for (b = 0; b < 10; b = b + 1) begin
                inv = 0;
                for (c = 0; c < VEC_N - 1; c = c + 1) begin
                    two = {vec[c + 1][140 - 50 * a +: 10], vec[c][140 - 50 * a +: 10]};
                    if (!TMDS_VALID[two[b +: 10]]) inv = inv + 1;
                end
                if (inv < least) begin least = inv; eye_off[4 * a +: 4] = b; end
            end
            $display("tmds_net: lane %0d has its word boundary at %0d, %0d of %0d decided words invalid", a,
                     eye_off[4 * a +: 4], least, VEC_N - 1);
        end
        wait (turn == 1);
        auto_on[2:0] = ~auto_off;
        period = EQ_PERIOD16;
        wait (turn == 5);                           // more than a window
        auto_on[5:3] = ~auto_off;
        off_all = 1'b1;
        repeat (4) @(negedge clk);
        auto_on[8:6] = ~auto_off;
        wait (li == 60 + VEC_L);
        missing = TO - FROM - compared;
        list_missing = VEC_L - 30 - 40 - list_compared;
        done = 1'b1;
    end
endmodule
