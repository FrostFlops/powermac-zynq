// Testbench of the oversampling receiver: tmds_osrx_rx (tmds_osrx on 150 MHz, FIFO, tmds_core on 75 MHz) +
// vid_measure + vid_conceal, fed with the 2.4 GS/s sample words that tmds_sampler2 would deliver (sixteen per
// 150 MHz clock, bit 15 the oldest).
// The source: a small video timing (140 x 30 pixels, 64 x 20 active, syncs active high), sent the HDMI way: every
// line has a data island in its blanking (preamble, guard band, 32 TERC4 words, guard band) and every active line a
// video preamble and guard band before it; 48.97 samples per pixel (49.01 MHz at 2.4 GS/s, as from the converter
// at the Mac's 800x600), with jitter of up to +-1 sample per clock edge that the data follows (what an MMCM cannot
// follow), a different sub-bit skew and a different bit offset of the word boundary per lane; on the clock pair,
// in 5 % of the periods a 2-sample glitch 16 samples after its falling edge (the glitch seen on that converter)
// and in 1 % a 6-sample one 8 samples after it. After the first checks the clock pair carries, for 800 pixels, a
// square wave of 1.9 periods (a disturbed clock, as while the converter's supply was changed on 2026-12-19: the average
// period follows it and then rejects every other real edge, until the watchdog restarts it).
// Some of the preambles are damaged, as the cable of 2026-12-22 does it: see fw1 / fw2 below.
// Checks: all lanes align, every active pixel of three frames decodes to its position (red = x, green = y,
// blue = x + 2y), neither islands nor guard bands count as video, vid_measure gives the timing, short glitches
// never count as edges and long ones are rejected, no word is invalid; after the disturbance the front end
// restarts its average by itself and three more frames decode without an error.
// This source has the clock period the echo canceller was trained for but no echo, where the canceller makes errors of
// its own: it has to switch itself off after the alignment, and again after the disturbance. tb_tmds_eq checks it on
// words of a real capture, where it has to switch itself on.
`timescale 1ns / 1ps

module tb_osrx;
    integer errors = 0;
    // tmds_eq, tmds_net and tmds_list on a real capture, against gen_tmds_eq.py
    wire       eq_done;
    wire [8:0]  eq_auto;
    wire [31:0] eq_missing, eq_bad, list_missing, list_bad;
    reg clk = 1'b0, vclk = 1'b0;                    // 150 and 75 MHz, from one MMCM in the design
    reg run = 1'b1;                                 // 0: this part has finished, tb_lcd_view still needs its frames
    always begin wait (run); #3.333 clk = ~clk; end
    initial begin #3.333; forever begin wait (run); #6.666 vclk = ~vclk; end end      // every rising edge on one of clk
    tb_tmds_eq u_tb_eq (.clk2(clk), .clk(vclk), .done(eq_done), .missing(eq_missing), .bad(eq_bad),
                        .list_missing(list_missing), .list_bad(list_bad), .auto_on(eq_auto));

    // the picture on the panel (lcd_view)
    wire        lcd_done;
    wire [31:0] lcd_checked, lcd_bad;
    tb_lcd_view u_tb_lcd (.done(lcd_done), .checked(lcd_checked), .bad(lcd_bad));

    localparam integer HA = 64, HFP = 8, HS = 12, HT = 140, VA = 20, VFP = 2, VS = 3, VT = 30;
    localparam integer ISL = 84;                    // data island: preamble 84..91, guard 92..93, TERC4 94..125,
                                                    // guard 126..127; video preamble 130..137, guard 138..139
    localparam integer FRAME = HT * VT;
    localparam integer NPIX = 128000;
    localparam integer NS = 6280000;                // samples per lane
    localparam real    T = 48.97;                   // samples per pixel
    localparam integer D_AT = 98000, D_LEN = 800;   // the disturbance, in pixels

    // ---- one frame of TMDS words per lane ----
    reg [9:0] fw0 [0:FRAME-1];
    reg [9:0] fw1 [0:FRAME-1];
    reg [9:0] fw2 [0:FRAME-1];
    integer cnt0, cnt1, cnt2;
    function [9:0] enc(input de, input [1:0] c, input [7:0] d, input integer lane);
        integer n1, n1m, i, cnt;
        reg [8:0] qm;
        reg [9:0] q;
        begin
            cnt = (lane == 0) ? cnt0 : (lane == 1) ? cnt1 : cnt2;
            if (!de) begin
                cnt = 0;
                case (c)
                    2'b00: q = 10'b1101010100;
                    2'b01: q = 10'b0010101011;
                    2'b10: q = 10'b0101010100;
                    default: q = 10'b1010101011;
                endcase
            end else begin
                n1 = 0;
                for (i = 0; i < 8; i = i + 1) n1 = n1 + d[i];
                qm[0] = d[0];
                if (n1 > 4 || (n1 == 4 && d[0] == 1'b0)) begin
                    for (i = 1; i < 8; i = i + 1) qm[i] = ~(qm[i - 1] ^ d[i]);
                    qm[8] = 1'b0;
                end else begin
                    for (i = 1; i < 8; i = i + 1) qm[i] = qm[i - 1] ^ d[i];
                    qm[8] = 1'b1;
                end
                n1m = 0;
                for (i = 0; i < 8; i = i + 1) n1m = n1m + qm[i];
                if (cnt == 0 || n1m == 4) begin
                    q = {~qm[8], qm[8], qm[8] ? qm[7:0] : ~qm[7:0]};
                    if (qm[8] == 1'b0) cnt = cnt + (8 - n1m) - n1m;
                    else cnt = cnt + n1m - (8 - n1m);
                end else if ((cnt > 0 && n1m > 4) || (cnt < 0 && n1m < 4)) begin
                    q = {1'b1, qm[8], ~qm[7:0]};
                    cnt = cnt + 2 * qm[8] + (8 - n1m) - n1m;
                end else begin
                    q = {1'b0, qm[8], qm[7:0]};
                    cnt = cnt - 2 * (1 - qm[8]) + n1m - (8 - n1m);
                end
            end
            if (lane == 0) cnt0 = cnt; else if (lane == 1) cnt1 = cnt; else cnt2 = cnt;
            enc = q;
        end
    endfunction

    // ---- the sample streams ----
    reg [NS-1:0] sc, s0, s1, s2;
    integer p, k, x, y, last_c, last_0, last_1, last_2, s, gr, glitches_put, long_glitches = 0;
    real t0, tb, te, jit;
    real jarr [0:NPIX];
    real tp;
    real skew [0:2];
    integer boff [0:2];
    reg de_, hs_, vs_;
    reg [9:0] wv;
    function [9:0] terc4(input [3:0] v);
        case (v)
            4'h0: terc4 = 10'b1010011100;  4'h1: terc4 = 10'b1001100011;  4'h2: terc4 = 10'b1011100100;
            4'h3: terc4 = 10'b1011100010;  4'h4: terc4 = 10'b0101110001;  4'h5: terc4 = 10'b0100011110;
            4'h6: terc4 = 10'b0110001110;  4'h7: terc4 = 10'b0100111100;  4'h8: terc4 = 10'b1011001100;
            4'h9: terc4 = 10'b0100111001;  4'hA: terc4 = 10'b0110011100;  4'hB: terc4 = 10'b1011000110;
            4'hC: terc4 = 10'b1010001110;  4'hD: terc4 = 10'b1001110001;  4'hE: terc4 = 10'b0101100011;
            default: terc4 = 10'b1011000011;
        endcase
    endfunction
    localparam [9:0] GB0 = 10'b1011001100, GB1 = 10'b0100110011;   // guard-band codes
    reg vpre;
    initial begin
        cnt0 = 0; cnt1 = 0; cnt2 = 0;
        for (p = 0; p < FRAME; p = p + 1) begin
            x = p % HT; y = p / HT;
            de_ = (x < HA) && (y < VA);
            hs_ = (x >= HA + HFP) && (x < HA + HFP + HS);
            vs_ = (y >= VA + VFP) && (y < VA + VFP + VS);
            vpre = ((y + 1) % VT) < VA;             // the next line is active
            fw0[p] = enc(de_, {vs_, hs_}, (x + 2 * y) % 256, 0);
            fw1[p] = enc(de_, 2'b00, y, 1);
            fw2[p] = enc(de_, 2'b00, x, 2);
            if (x >= ISL && x < ISL + 8) begin                          // island preamble: CTL0 = CTL2 = 1
                fw1[p] = enc(1'b0, 2'b01, 8'd0, 1);
                fw2[p] = enc(1'b0, 2'b01, 8'd0, 2);
                // every third line with a preamble that a cable has damaged (seen on 2026-12-22): only its first 3 words
                // are still tokens, 1 on lane 2; the island must not be taken for a picture all the same
                if (y % 3 == 1 && y < VT - 2 && x >= ISL + 3) begin
                    fw0[p] = terc4(4'd8);
                    fw1[p] = terc4(4'd4);
                end
                if (y % 3 == 1 && y < VT - 2 && x >= ISL + 1) fw2[p] = terc4(4'd4);
                // only the last token gone, and only on lane 2 (2026-12-23): lane 2 then seems to be a word early. In
                // the last two blank lines, and after line 9: the deskew must not learn from islands
                if ((y >= VT - 2 || y == 9) && x == ISL + 7) fw2[p] = terc4(4'd4);
            end else if (x == ISL + 8 || x == ISL + 9 || x == ISL + 42 || x == ISL + 43) begin  // island guard
                fw0[p] = terc4({2'b11, vs_, hs_});
                fw1[p] = GB1;
                fw2[p] = GB1;
            end else if (x >= ISL + 10 && x < ISL + 42) begin           // TERC4 data
                fw0[p] = terc4({$random} % 4 * 4 + {vs_, hs_});
                fw1[p] = terc4({$random} % 16);
                fw2[p] = terc4({$random} % 16);
            end else if (vpre && x >= HT - 10 && x < HT - 2) begin      // video preamble: CTL0 = 1, CTL2 = 0
                fw1[p] = enc(1'b0, 2'b01, 8'd0, 1);
                fw2[p] = enc(1'b0, 2'b00, 8'd0, 2);
                if (y == 8 && x == HT - 3) fw2[p] = terc4(4'd4);         // once before a picture line, too
            end else if (vpre && x >= HT - 2) begin                     // video guard band
                fw0[p] = GB0;
                fw1[p] = GB1;
                fw2[p] = GB0;
            end
        end
        skew[0] = 0.0; skew[1] = 1.8; skew[2] = 3.2;            // samples, under one bit
        boff[0] = 2;   boff[1] = 5;   boff[2] = 0;              // whole bits of word-boundary offset
        sc = {NS{1'b0}}; s0 = {NS{1'b0}}; s1 = {NS{1'b0}}; s2 = {NS{1'b0}};
        last_c = -1; last_0 = -1; last_1 = -1; last_2 = -1;
        glitches_put = 0;
        // jitter moves every clock edge by up to one sample, and the transmitter's bit cells follow: each is a
        // tenth of its own clock period (the converter of 2026-12-18 behaves so: its data follows the clock's
        // period-to-period changes)
        for (p = 0; p <= NPIX; p = p + 1) jarr[p] = ($random % 1000) / 1000.0;     // -1 .. +1 samples
        for (p = 0; p < NPIX; p = p + 1) begin
            t0 = 50.0 + p * T + jarr[p];
            tp = T + jarr[p + 1] - jarr[p];        // this period
            for (k = 0; k < 10; k = k + 1) begin
                te = t0 + (k + 1) * tp / 10.0;
                // clock: high for bits 0..4
                for (s = last_c + 1; s <= te && s < NS; s = s + 1) sc[s] = (k < 5);
                last_c = s - 1;
                // data: slot bit k carries bit (10p + k - boff) of the lane's stream
                te = t0 + (k + 1) * tp / 10.0 + skew[0];
                wv = fw0[((10 * p + k - boff[0] + 10 * FRAME) / 10) % FRAME];
                for (s = last_0 + 1; s <= te && s < NS; s = s + 1) s0[s] = wv[(10 * p + k - boff[0] + 10 * FRAME) % 10];
                last_0 = s - 1;
                te = t0 + (k + 1) * tp / 10.0 + skew[1];
                wv = fw1[((10 * p + k - boff[1] + 10 * FRAME) / 10) % FRAME];
                for (s = last_1 + 1; s <= te && s < NS; s = s + 1) s1[s] = wv[(10 * p + k - boff[1] + 10 * FRAME) % 10];
                last_1 = s - 1;
                te = t0 + (k + 1) * tp / 10.0 + skew[2];
                wv = fw2[((10 * p + k - boff[2] + 10 * FRAME) / 10) % FRAME];
                for (s = last_2 + 1; s <= te && s < NS; s = s + 1) s2[s] = wv[(10 * p + k - boff[2] + 10 * FRAME) % 10];
                last_2 = s - 1;
            end
            // glitches on the clock: 2 samples high 16 samples after the falling edge, or 6 samples 8 after it
            gr = {$random} % 100;
            if (gr < 5) begin
                s = $rtoi(t0 + 5 * tp / 10.0) + 16;
                if (s + 1 < NS) begin sc[s] = 1'b1; sc[s + 1] = 1'b1; glitches_put = glitches_put + 1; end
            end else if (gr == 5) begin
                s = $rtoi(t0 + 5 * tp / 10.0) + 8;
                if (s + 5 < NS) begin sc[s +: 6] = 6'h3F; long_glitches = long_glitches + 1; end
            end
        end
        // the disturbance: a square wave of 1.9 periods on the clock pair, the data pairs go on (93 samples: the
        // average only follows periods up to 96)
        for (s = $rtoi(50.0 + D_AT * T); s < $rtoi(50.0 + (D_AT + D_LEN) * T); s = s + 1)
            sc[s] = ((s % $rtoi(1.9 * T)) < $rtoi(0.95 * T));
        $display("samples ready: %0d pixels, %0d short and %0d long glitches put on the clock", NPIX,
                 glitches_put, long_glitches);
    end

    // ---- feed the receiver sixteen samples per clock ----
    integer wi = 0;
    reg [15:0] q_clk = 16'd0, q_d0 = 16'd0, q_d1 = 16'd0, q_d2 = 16'd0;
    integer b;
    always @(posedge clk) begin
        for (b = 0; b < 16; b = b + 1) begin        // bit 15 = oldest sample
            q_clk[15 - b] <= sc[16 * wi + b];
            q_d0[15 - b]  <= s0[16 * wi + b];
            q_d1[15 - b]  <= s1[16 * wi + b];
            q_d2[15 - b]  <= s2[16 * wi + b];
        end
        if (16 * wi + 32 < NS) wi <= wi + 1;
    end

    // ---- receiver ----
    wire [31:0] n_edges, n_rejected, n_long, n_over, n_restart;
    wire [11:0] period16;
    wire        fe_stable;
    reg start = 1'b1;
    initial begin repeat (200) @(posedge vclk); start <= 1'b0; end
    wire [2:0] aligned, lane_de, lane_valid;
    wire [14:0] eye_tap;
    wire [11:0] eye_off;
    wire [17:0] eye_width;
    wire [95:0] good_map, lane_errors;
    wire [47:0] sweeps;
    wire [7:0] skew0, skew2, red, green, blue;
    wire de, hs, vs, pce;
    wire [95:0] fixes;
    wire [2:0] eq_on;
    reg  [2:0] eq_seen = 3'b000;                    // on during the sweep
    always @(posedge vclk) if (aligned == 3'b000) eq_seen <= eq_seen | eq_on;
    tmds_osrx_rx #(.WINDOW_LOG2(10)) rx (
        .clk(clk), .q_clk(q_clk), .q_d0(q_d0), .q_d1(q_d1), .q_d2(q_d2), .n_edges(n_edges),
        .n_rejected(n_rejected), .n_long(n_long), .n_restart(n_restart), .period16(period16), .stable(fe_stable),
        .n_over(n_over),
        .pclk(vclk), .start(start), .hold(1'b0), .eq_off(1'b0), .eq_on(eq_on), .pce(pce), .de(de), .hs(hs), .vs(vs), .red(red), .green(green),
        .blue(blue), .lane_de(lane_de), .lane_valid(lane_valid), .aligned(aligned), .eye_tap(eye_tap),
        .eye_off(eye_off), .eye_width(eye_width), .good_map(good_map), .sweeps(sweeps), .errors(lane_errors),
        .skew0(skew0), .skew2(skew2), .fixes(fixes)
    );
    wire frame_tick;
    wire [15:0] h_period, h_active, v_active, hs_period, hs_high, frames;
    wire [31:0] frame_clocks, vs_period, vs_high;
    vid_measure #(.FRAME_GAP(500)) meas (
        .clk(vclk), .ce(pce), .de(de), .hs(hs), .vs(vs), .frame_tick(frame_tick), .h_period(h_period),
        .h_active(h_active), .v_active(v_active), .frame_clocks(frame_clocks), .hs_period(hs_period),
        .hs_high(hs_high), .vs_period(vs_period), .vs_high(vs_high), .frames(frames)
    );

    reg armed = 1'b0;
    // ---- error concealment: with no invalid word it passes every pixel through, one pixel later ----
    wire de_c; wire [7:0] red_c, green_c, blue_c; wire [31:0] replaced;
    vid_conceal conceal (.clk(vclk), .ce(pce), .de(de), .red(red), .green(green), .blue(blue), .valid(lane_valid),
                         .de_o(de_c), .red_o(red_c), .green_o(green_c), .blue_o(blue_c), .replaced(replaced));
    reg de_d = 1'b0; reg [7:0] r_d = 8'd0, g_d = 8'd0, b_d = 8'd0;
    integer conceal_bad = 0;
    always @(posedge vclk) if (pce) begin
        de_d <= de; r_d <= red; g_d <= green; b_d <= blue;
        if (armed && (de_c !== de_d || (de_d && (red_c !== r_d || green_c !== g_d || blue_c !== b_d))))
            conceal_bad = conceal_bad + 1;
    end

    // ---- pixel checker (on the pixel strobe; frames from gaps in de) ----
    reg de_q = 1'b0, vseen = 1'b0;
    reg [7:0] cx = 8'd0, cy = 8'd0;
    integer since = 0, checked = 0, bad_pix = 0;
    always @(posedge vclk) if (pce) begin
        de_q <= de;
        since = since + 1;
        if (de && !de_q) since = 0;
        if (!de && since == 2 * HT + 1) begin
            cy <= 8'd0;
            vseen <= 1'b1;
        end else if (!de && de_q)
            cy <= cy + 8'd1;
        if (de) cx <= cx + 8'd1;
        else cx <= 8'd0;
        if (armed && vseen && de) begin
            checked = checked + 1;
            if (red !== cx || green !== cy || blue !== (cx + 2 * cy) % 256 || lane_de !== 3'b111) begin
                bad_pix = bad_pix + 1;
                if (bad_pix <= 5)
                    $display("pixel x=%0d y=%0d: got r=%0d g=%0d b=%0d lane_de=%b", cx, cy, red, green, blue, lane_de);
            end
        end
    end

    task expect(input [255:0] what, input integer got, input integer want);
        if (got !== want) begin
            errors = errors + 1;
            $display("FAIL %0s: %0d, expected %0d", what, got, want);
        end else
            $display("ok   %0s: %0d", what, got);
    endtask
    task expect_range(input [255:0] what, input integer got, input integer lo, input integer hi);
        if (got < lo || got > hi) begin
            errors = errors + 1;
            $display("FAIL %0s: %0d, expected %0d .. %0d", what, got, lo, hi);
        end else
            $display("ok   %0s: %0d", what, got);
    endtask

    integer e0, e1, e2, npx, rp0, nl0, fx0;
    initial begin
        wait (aligned == 3'b111);
        wait (eq_on == 3'b000);                     // the echo canceller finds the link clean: a second sweep
        wait (aligned == 3'b000);
        wait (aligned == 3'b111);
        $display("aligned at %0t: phases %0d %0d %0d, offsets %0d %0d %0d, eye widths %0d %0d %0d", $time,
                 eye_tap[4:0], eye_tap[9:5], eye_tap[14:10], eye_off[3:0], eye_off[7:4], eye_off[11:8],
                 eye_width[5:0], eye_width[11:6], eye_width[17:12]);
        expect_range("eye width lane 0", eye_width[5:0], 10, 32);
        expect_range("eye width lane 1", eye_width[11:6], 10, 32);
        expect_range("eye width lane 2", eye_width[17:12], 10, 32);
        npx = 0;
        while (npx < 2 * FRAME) begin @(posedge vclk); if (pce) npx = npx + 1; end
        e0 = lane_errors[31:0]; e1 = lane_errors[63:32]; e2 = lane_errors[95:64]; rp0 = replaced; nl0 = n_long;
        fx0 = fixes[31:0] + fixes[63:32] + fixes[95:64];
        armed = 1'b1;
        npx = 0;
        while (npx < 3 * FRAME) begin @(posedge vclk); if (pce) npx = npx + 1; end
        armed = 1'b0;
        expect("echo canceller on during the sweep", eq_seen, 7);
        expect("echo canceller off on this clean link", eq_on, 0);
        expect("invalid words lane 0 (3 frames)", lane_errors[31:0] - e0, 0);
        expect("invalid words lane 1 (3 frames)", lane_errors[63:32] - e1, 0);
        expect("invalid words lane 2 (3 frames)", lane_errors[95:64] - e2, 0);
        expect("pixels checked", checked, 3 * HA * VA);
        expect("bad pixels", bad_pix, 0);
        expect("h_period", h_period, HT);
        expect("h_active", h_active, HA);
        expect("v_active", v_active, VA);
        expect("frame_clocks (pixels)", frame_clocks, FRAME);
        expect("hs_period", hs_period, HT);
        expect("hs_high", hs_high, HS);
        expect_range("average period x16", period16, 777, 790);
        expect_range("rejected steps (long glitches)", n_rejected, 1, long_glitches);
        expect("periods that gave two words", n_long - nl0, 0);
        expect("restarts of the average", n_restart, 0);
        expect("words lost in the FIFO", n_over, 0);
        expect("words corrected", fixes[31:0] + fixes[63:32] + fixes[95:64] - fx0, 0);
        expect("pixels changed by vid_conceal", conceal_bad, 0);
        expect("colours replaced by vid_conceal", replaced - rp0, 0);
        // ---- the disturbance, then the same checks again ----
        wait (n_restart != 0);
        $display("average restarted at %0t", $time);
        wait (fe_stable);
        npx = 0;
        while (npx < 2 * FRAME) begin @(posedge vclk); if (pce) npx = npx + 1; end
        e0 = lane_errors[31:0]; e1 = lane_errors[63:32]; e2 = lane_errors[95:64]; rp0 = replaced;
        checked = 0; bad_pix = 0; conceal_bad = 0;
        armed = 1'b1;
        npx = 0;
        while (npx < 3 * FRAME) begin @(posedge vclk); if (pce) npx = npx + 1; end
        armed = 1'b0;
        $display("after the disturbance:");
        expect("echo canceller off", eq_on, 0);
        expect("invalid words lane 0 (3 frames)", lane_errors[31:0] - e0, 0);
        expect("invalid words lane 1 (3 frames)", lane_errors[63:32] - e1, 0);
        expect("invalid words lane 2 (3 frames)", lane_errors[95:64] - e2, 0);
        expect("pixels checked", checked, 3 * HA * VA);
        expect("bad pixels", bad_pix, 0);
        expect("h_active", h_active, HA);
        expect("v_active", v_active, VA);
        expect_range("average period x16", period16, 777, 790);
        expect("restarts of the average", n_restart, 1);
        expect("pixels changed by vid_conceal", conceal_bad, 0);
        wait (eq_done);
        run = 1'b0;
        wait (lcd_done);
        expect("lcd_view: pixels checked", lcd_checked, 2 * 800 * 480);
        expect("lcd_view: faults", lcd_bad, 0);
        expect("sweeps lane 0", sweeps[15:0], 2);
        expect("tmds_net: words not compared with the model", eq_missing, 0);
        expect("tmds_net: words that differ", eq_bad, 0);
        expect("tmds_list: words not compared with the model", list_missing, 0);
        expect("tmds_list: words that differ", list_bad, 0);
        expect("tmds_eq_auto: off at another clock", eq_auto[2:0], 0);
        expect("tmds_eq_auto: on with the echo", eq_auto[5:3], 7);
        expect("tmds_eq_auto: off by eq_off", eq_auto[8:6], 0);
        if (errors == 0) $display("ACZ_TB_PASS");
        else $display("ACZ_TB_FAIL %0d", errors);
        $finish;
    end
    initial begin
        #3_050_000;
        wait (run);
        $display("ACZ_TB_FAIL timeout, aligned = %b, edges %0d, restarts %0d, stable %b, average x16 %0d", aligned,
                 n_edges, n_restart, fe_stable, period16);
        $display("good maps %b %b %b, sweeps %0d %0d %0d, phases %0d %0d %0d, offsets %0d %0d %0d",
                 good_map[95:64], good_map[63:32], good_map[31:0], sweeps[47:32], sweeps[31:16], sweeps[15:0],
                 eye_tap[14:10], eye_tap[9:5], eye_tap[4:0], eye_off[11:8], eye_off[7:4], eye_off[3:0]);
        $finish;
    end
endmodule
