// Testbench of tmds_core and vid_measure. A small video timing (100 x 30 pixels per frame, 64 x 20 active,
// syncs active high) is DVI-encoded per lane (encoder with running disparity, control tokens in the blanking),
// delayed per lane by a whole number of pixels (skew 0 / 2 / 1) and cut into 10-bit words at a bit offset that
// depends on the IDELAY tap the receiver asks for: every 20 taps is one bit; the first 4 taps after each bit
// boundary are noisy (random bit flips), the rest clean. The pixel values encode their position, so the
// checker needs no latency: red = x, green = y, blue = x + 2y.
// Checks: each lane picks the middle of its 16-tap eye, the deskew finds the skews (against lane 1), no invalid
// word after alignment, every active pixel of three frames decodes to its position, and vid_measure reports the
// timing. Then lane 0 turns into random words (a broken pair, as with the converter of 2026-12-18) and the
// alignment restarts: lanes 1 and 2 must align again, red and green of every pixel must still match their
// position, and the timing (from the majority de) must stay right.
`timescale 1ns / 1ps

module tb_tmds_core;
    integer errors = 0;
    reg clk = 1'b0;
    always #5 clk = ~clk;

    // ---- source timing ----
    localparam integer HA = 64, HFP = 8, HS = 12, HT = 100, VA = 20, VFP = 2, VS = 3, VT = 30;
    reg [7:0] x = 8'd0, y = 8'd0;
    always @(posedge clk) begin
        if (x == HT - 1) begin
            x <= 8'd0;
            y <= (y == VT - 1) ? 8'd0 : y + 8'd1;
        end else
            x <= x + 8'd1;
    end
    wire s_de = (x < HA) && (y < VA);
    wire s_hs = (x >= HA + HFP) && (x < HA + HFP + HS);
    wire s_vs = (y >= VA + VFP) && (y < VA + VFP + VS);
    wire [7:0] s_r = x, s_g = y, s_b = x + 2 * y;

    // ---- DVI encoders ----
    wire [9:0] q0, q1, q2;
    tb_tmds_enc e0 (.clk(clk), .de(s_de), .c({s_vs, s_hs}), .d(s_b), .q(q0));
    tb_tmds_enc e1 (.clk(clk), .de(s_de), .c(2'b00), .d(s_g), .q(q1));
    tb_tmds_enc e2 (.clk(clk), .de(s_de), .c(2'b00), .d(s_r), .q(q2));

    // ---- per lane: skew, bit history, tap-dependent sampling ----
    reg [9:0] sk1 [0:1];
    reg [9:0] sk2;
    always @(posedge clk) begin
        sk1[0] <= q1;
        sk1[1] <= sk1[0];
        sk2 <= q2;
    end
    wire [9:0] lw0 = q0, lw1 = sk1[1], lw2 = sk2;    // lane 1 two pixels late, lane 2 one

    reg [63:0] h0 = 64'd0, h1 = 64'd0, h2 = 64'd0;    // bit 0 oldest
    always @(posedge clk) begin
        h0 <= {lw0, h0[63:10]};
        h1 <= {lw1, h1[63:10]};
        h2 <= {lw2, h2[63:10]};
    end
    wire [14:0] tap;
    wire [2:0] tap_ld;
    reg  [4:0] tap_r [0:2];
    initial begin tap_r[0] = 5'd0; tap_r[1] = 5'd0; tap_r[2] = 5'd0; end
    always @(posedge clk) begin
        if (tap_ld[0]) tap_r[0] <= tap[4:0];
        if (tap_ld[1]) tap_r[1] <= tap[9:5];
        if (tap_ld[2]) tap_r[2] <= tap[14:10];
    end
    // eye model: bit boundary at tap bk + 20 n; taps bk+20n .. +3 noisy; shift = n
    function [9:0] sample(input [63:0] h, input integer base_off, input integer bk, input [4:0] t);
        integer u, n, pos, start;
        reg [9:0] w;
        begin
            u = t - bk;
            n = (u >= 0) ? u / 20 : -1;
            pos = u - 20 * n;
            start = 20 + base_off + n;
            w = h[start +: 10];
            if (pos < 4 && ($random & 1))
                w = w ^ (10'd1 << ({$random} % 10));
            sample = w;
        end
    endfunction
    reg [29:0] raw = 30'd0;
    reg lane0_broken = 1'b0, all_broken = 1'b0;
    integer b0 = 3, b1 = 7, b2 = 0;                 // bit offset of each lane's words (moves after a reset)
    always @(posedge clk) begin
        raw[9:0]   <= (lane0_broken || all_broken) ? {$random} % 1024 : sample(h0, b0, 5,  tap_r[0]);
        raw[19:10] <= all_broken ? {$random} % 1024 : sample(h1, b1, 12, tap_r[1]);
        raw[29:20] <= all_broken ? {$random} % 1024 : sample(h2, b2, 0,  tap_r[2]);
    end

    // ---- receiver ----
    reg start = 1'b1;
    initial begin repeat (20) @(posedge clk); start <= 1'b0; end
    reg check_blue = 1'b1;
    reg hold = 1'b0;
    wire [2:0] aligned;
    wire [14:0] eye_tap;
    wire [11:0] eye_off;
    wire [17:0] eye_width;
    wire [95:0] good_map, lane_errors;
    wire [47:0] sweeps;
    wire [7:0] skew0, skew2, red, green, blue;
    wire de, hs, vs;
    wire [2:0] lane_de, lane_valid;
    tmds_core #(.WINDOW_LOG2(10)) dut (
        .clk(clk), .ce(1'b1), .ce_o(), .start(start), .hold(hold), .raw(raw), .conf(120'd0), .fixes(),
        .tap(tap), .tap_ld(tap_ld), .aligned(aligned), .eye_tap(eye_tap),
        .eye_off(eye_off), .eye_width(eye_width), .good_map(good_map), .sweeps(sweeps), .errors(lane_errors),
        .skew0(skew0), .skew2(skew2), .de(de), .hs(hs), .vs(vs), .red(red), .green(green), .blue(blue),
        .lane_de(lane_de), .lane_valid(lane_valid)
    );
    wire frame_tick;
    wire [15:0] h_period, h_active, v_active, hs_period, hs_high, frames;
    wire [31:0] frame_clocks, vs_period, vs_high;
    vid_measure #(.FRAME_GAP(500)) meas (
        .clk(clk), .ce(1'b1), .de(de), .hs(hs), .vs(vs), .frame_tick(frame_tick), .h_period(h_period), .h_active(h_active),
        .v_active(v_active), .frame_clocks(frame_clocks), .hs_period(hs_period), .hs_high(hs_high),
        .vs_period(vs_period), .vs_high(vs_high), .frames(frames)
    );

    // ---- pixel checker: armed after alignment and two frames. Frames are found from gaps in de (as the hardware
    // does), not from vs, which comes from lane 0 and is garbage while that lane is broken. ----
    reg armed = 1'b0, de_q = 1'b0;
    reg [7:0] cx = 8'd0, cy = 8'd0;
    reg       vseen = 1'b0;
    integer   since = 0;
    integer checked = 0, bad_pix = 0;
    always @(posedge clk) begin
        de_q <= de;
        since = since + 1;
        if (de && !de_q)
            since = 0;
        if (!de && since == 2 * HT + 1) begin      // two line periods without de: vertical blanking
            cy <= 8'd0;
            vseen <= 1'b1;
        end else if (!de && de_q)
            cy <= cy + 8'd1;
        if (de) cx <= cx + 8'd1;
        else cx <= 8'd0;
        if (armed && vseen && de) begin
            checked = checked + 1;
            if (red !== cx || green !== cy || (check_blue && (blue !== (cx + 2 * cy) % 256 || lane_de !== 3'b111))
                    || lane_de[2:1] !== 2'b11) begin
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

    initial begin
        wait (aligned == 3'b111);
        $display("aligned at %0t, good maps %h %h %h", $time, good_map[95:64], good_map[63:32], good_map[31:0]);
        repeat (2 * HT * VT) @(posedge clk);
        armed = 1'b1;
        repeat (3 * HT * VT) @(posedge clk);
        expect("lane 0 eye tap", eye_tap[4:0], 17);
        expect("lane 1 eye tap", eye_tap[9:5], 24);
        expect("lane 2 eye tap", eye_tap[14:10], 12);
        expect("lane 0 eye width", eye_width[5:0], 16);
        expect("lane 1 eye width", eye_width[11:6], 16);
        expect("lane 2 eye width", eye_width[17:12], 16);
        expect("lane 0 invalid words", lane_errors[31:0], 0);
        expect("lane 1 invalid words", lane_errors[63:32], 0);
        expect("lane 2 invalid words", lane_errors[95:64], 0);
        // The measured skew is the source skew (2 / 1) give or take one word, depending on where each lane's
        // word boundary falls in the gearbox; the pixel check below shows whether the deskew is right.
        // against lane 1: lane 0 is 2 pixels earlier and lane 2 one, give or take one word from the gearbox
        $display("skew lane 0 %0d, lane 2 %0d (against lane 1)", $signed(skew0), $signed(skew2));
        if ($signed(skew0) < -3 || $signed(skew0) > -1 || $signed(skew2) < -2 || $signed(skew2) > 0) begin
            errors = errors + 1;
            $display("FAIL skew outside the expected range");
        end
        expect("h_period", h_period, HT);
        expect("h_active", h_active, HA);
        expect("v_active", v_active, VA);
        expect("frame_clocks", frame_clocks, HT * VT);
        expect("hs_period", hs_period, HT);
        expect("hs_high", hs_high, HS);
        expect("vs_period", vs_period, HT * VT);
        expect("vs_high", vs_high, HT * VS);
        expect("pixels checked", checked, 3 * HA * VA);
        expect("bad pixels", bad_pix, 0);
        // ---- a loss of lock: hold while all lanes carry garbage; the ISERDES come back with the word boundary
        // elsewhere (each lane's bit offset moves); the lanes must keep their taps and find the new offset ----
        armed = 1'b0;
        all_broken = 1'b1;
        hold = 1'b1;
        repeat (2000) @(posedge clk);
        b0 = 6; b1 = 2; b2 = 4;
        all_broken = 1'b0;
        repeat (5) @(posedge clk);
        hold = 1'b0;
        repeat (2 * HT * VT + 1200) @(posedge clk);
        checked = 0;
        bad_pix = 0;
        armed = 1'b1;
        repeat (HT * VT) @(posedge clk);
        armed = 1'b0;
        expect("after a hold: lanes aligned", aligned, 7);
        expect("after a hold: sweeps of lane 1 (no new sweep)", sweeps[31:16], 1);
        expect("after a hold: lane 1 eye tap", eye_tap[9:5], 24);
        expect("after a hold: pixels checked", checked, HA * VA);
        expect("after a hold: bad pixels", bad_pix, 0);
        // ---- lane 0 broken ----
        armed = 1'b0;
        check_blue = 1'b0;
        lane0_broken = 1'b1;
        @(posedge clk) start <= 1'b1;
        repeat (4) @(posedge clk);
        start <= 1'b0;
        repeat (100) @(posedge clk);
        wait (aligned[2:1] == 2'b11);
        $display("lanes 1 and 2 aligned again at %0t with lane 0 broken (aligned = %b)", $time, aligned);
        repeat (3 * HT * VT) @(posedge clk);
        checked = 0;
        bad_pix = 0;
        armed = 1'b1;
        repeat (3 * HT * VT) @(posedge clk);
        armed = 1'b0;
        expect("broken lane 0: lane 1 eye tap", eye_tap[9:5], 24);
        expect("broken lane 0: lane 2 eye tap", eye_tap[14:10], 12);
        expect("broken lane 0: lane 1 invalid words", lane_errors[63:32], 0);
        expect("broken lane 0: lane 2 invalid words", lane_errors[95:64], 0);
        expect("broken lane 0: h_period", h_period, HT);
        expect("broken lane 0: h_active", h_active, HA);
        expect("broken lane 0: v_active", v_active, VA);
        expect("broken lane 0: pixels checked", checked, 3 * HA * VA);
        expect("broken lane 0: pixels with wrong red or green", bad_pix, 0);
        if (errors == 0) $display("ACZ_TB_PASS");
        else $display("ACZ_TB_FAIL %0d", errors);
        $finish;
    end
    initial begin
        #5_000_000;
        $display("ACZ_TB_FAIL timeout, aligned = %b", aligned);
        $finish;
    end
endmodule

// DVI 1.0 TMDS encoder (behavioural, for the testbench): one word per clock, registered.
module tb_tmds_enc (
    input  wire       clk,
    input  wire       de,
    input  wire [1:0] c,
    input  wire [7:0] d,
    output reg  [9:0] q = 10'd0
);
    integer cnt = 0;
    integer n1, n1m, i;
    reg [8:0] qm;
    always @(posedge clk) begin
        if (!de) begin
            cnt = 0;
            case (c)
                2'b00: q <= 10'b1101010100;
                2'b01: q <= 10'b0010101011;
                2'b10: q <= 10'b0101010100;
                default: q <= 10'b1010101011;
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
                q <= {~qm[8], qm[8], qm[8] ? qm[7:0] : ~qm[7:0]};
                if (qm[8] == 1'b0) cnt = cnt + (8 - n1m) - n1m;
                else cnt = cnt + n1m - (8 - n1m);
            end else if ((cnt > 0 && n1m > 4) || (cnt < 0 && n1m < 4)) begin
                q <= {1'b1, qm[8], ~qm[7:0]};
                cnt = cnt + 2 * qm[8] + (8 - n1m) - n1m;
            end else begin
                q <= {1'b0, qm[8], qm[7:0]};
                cnt = cnt - 2 * (1 - qm[8]) + n1m - (8 - n1m);
            end
        end
    end
endmodule
