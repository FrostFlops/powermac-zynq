// The received picture on the 800x480 panel at J5, without a frame buffer: the panel runs at the source's own frame
// rate, a few lines behind it. More than 540 active lines are shrunk by 4/5 (800x600 fits exactly): panel line j lies
// at source line 5j/4 and mixes that line and the next one in quarters, so that no line of small text is lost. Up to
// 540 lines are shown one to one. Columns are not scaled; what lies beyond 800 columns or below the panel is cut off,
// and what a smaller picture leaves free is black.
//
// pclk side: four lines of pixels in a ring, and a pulse for every panel line, 5/4 (or 1) source lines apart,
// counted in pixels from the first active line of the frame. The first pulse comes 5/4 lines after that line began:
// the two source lines of panel line j are then being written or done, faster than the panel reads them, and are
// overwritten four lines later. The pulses go on through the vertical blanking.
// lclk side: a pulse starts a line of H_SYNC + H_BACK + 800 clocks and the rest until the next pulse; 5/4 lines of
// the Mac's 800x600 at 74 Hz are 25.26 us, 1010 clocks of 40 MHz, 533 or 534 lines per frame.
// The backlight is off without a picture (no new frame for 2^26 lclk, 1.7 s).
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module lcd_view #(
    parameter integer FRAME_GAP = 2048,             // pixels without de before a new frame
    parameter integer H_SYNC = 48,
    parameter integer H_BACK = 32,
    parameter integer V_FRONT = 11,                 // lines between the picture and the vertical sync
    parameter integer V_SYNC = 2,
    parameter integer DARK_LOG2 = 26
) (
    input  wire        pclk,
    input  wire        ce,                          // a new pixel
    input  wire        de,
    input  wire [7:0]  red,
    input  wire [7:0]  green,
    input  wire [7:0]  blue,
    input  wire [15:0] h_period,                    // of vid_measure: pixels per line, active lines
    input  wire [15:0] v_active,
    input  wire        lclk,                        // panel pixel clock
    output reg         lcd_hs = 1'b1,
    output reg         lcd_vs = 1'b1,
    output reg         lcd_de = 1'b0,
    output reg  [15:0] lcd_data = 16'd0,
    output reg         lcd_bl = 1'b0
);
    // ---- pclk: pixels into the ring ----
    // The source's size counts once two frames in a row agree on it: vid_measure takes the line length from the last
    // two edges of de in a frame, and one bad edge must not spoil the next frame.
    reg         de_q = 1'b0;
    reg  [15:0] gap = 16'd0;
    reg  [15:0] h_was = 16'd0, v_was = 16'd0;       // as measured one frame ago
    reg  [15:0] h_ok = 16'd0, v_ok = 16'd0;         // accepted
    wire        same = h_period == h_was && v_active == v_was && h_period != 16'd0;
    wire [15:0] h_now = same ? h_period : h_ok, v_now = same ? v_active : v_ok;
    reg  [15:0] since = 16'hFFFF;                   // pixels since the line began (saturates)
    reg  [1:0]  y = 2'd0;                           // line in the ring
    reg         shrink = 1'b0;
    reg  [15:0] pitch = 16'd1300;                   // pixels between panel lines
    reg  [15:0] cnt = 16'd0;
    reg  [9:0]  line = 10'd1023;                    // panel line of the next pulse (saturates)
    reg         run = 1'b0;
    reg         tog = 1'b0;                         // changes with every pulse
    reg  [9:0]  p_line = 10'd1023;                  // the pulse's line, scale and the source's lines, steady until the next
    reg         p_shrink = 1'b0;
    reg  [10:0] p_rows = 11'd0;
    wire        first = de && !de_q && gap >= FRAME_GAP;       // first pixel of a frame
    // a line begins with de, but not before 3/4 of the line before it: a gap inside a line is black, not a new line
    wire        begins = first || (de && !de_q && since >= h_ok - {2'b00, h_ok[15:2]});
    wire [1:0]  y_now = first ? 2'd0 : begins ? y + 2'd1 : y;
    wire [15:0] x_now = begins ? 16'd0 : since;
    always @(posedge pclk) if (ce) begin
        de_q <= de;
        if (de) gap <= 16'd0;
        else if (gap != 16'hFFFF) gap <= gap + 16'd1;
        y <= y_now;
        if (x_now != 16'hFFFF) since <= x_now + 16'd1;
        if (first) begin
            h_was  <= h_period;
            v_was  <= v_active;
            h_ok   <= h_now;
            v_ok   <= v_now;
            shrink <= v_now > 16'd540;
            pitch  <= (v_now > 16'd540) ? h_now + {2'b00, h_now[15:2]} : h_now;
            cnt    <= 16'd0;
            line   <= 10'd0;
            run    <= h_now != 16'd0;
        end else if (run) begin
            if (cnt >= pitch - 16'd1) begin
                cnt      <= 16'd0;
                tog      <= !tog;
                p_line   <= line;
                p_shrink <= shrink;
                p_rows   <= (v_ok > 16'd2047) ? 11'd2047 : v_ok[10:0];
                if (line != 10'd1023) line <= line + 10'd1;
                else run <= 1'b0;                   // the source has stopped
            end else
                cnt <= cnt + 16'd1;
        end
    end
    (* ram_style = "block" *) reg [23:0] ram0 [0:4095];
    (* ram_style = "block" *) reg [23:0] ram1 [0:4095];
    wire [23:0] pixel = de ? {red, green, blue} : 24'd0;       // black beside a narrow picture
    always @(posedge pclk) if (ce && x_now < 16'd800) begin
        ram0[{y_now, x_now[9:0]}] <= pixel;
        ram1[{y_now, x_now[9:0]}] <= pixel;
    end

    // ---- lclk: a line per pulse ----
    (* ASYNC_REG = "TRUE" *) reg t1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg t2 = 1'b0;
    reg         t3 = 1'b0;
    reg  [11:0] h = 12'hFFF;                        // clocks since the pulse (saturates)
    reg         act = 1'b0;
    reg  [1:0]  la = 2'd0, frac = 2'd0;             // first of the two source lines, quarters of the second
    reg         vs = 1'b1;
    localparam integer H_ON = H_SYNC + H_BACK;
    wire [9:0]  j = p_line;
    wire [11:0] j5 = {2'b00, j} + {j, 2'b00};       // 5 j
    reg  [DARK_LOG2:0] dark = {1'b1, {DARK_LOG2{1'b0}}};
    always @(posedge lclk) begin
        t1 <= tog;
        t2 <= t1;
        t3 <= t2;
        if (t3 != t2) begin
            h    <= 12'd0;
            act  <= j < 10'd480 && {1'b0, p_shrink ? j5[11:2] : j} < p_rows;
            la   <= p_shrink ? j5[3:2] : j[1:0];
            frac <= p_shrink ? j5[1:0] : 2'd0;
            vs   <= !(j >= 480 + V_FRONT && j < 480 + V_FRONT + V_SYNC);
        end else if (h != 12'hFFF)
            h <= h + 12'd1;
        if (t3 != t2 && j == 10'd0) dark <= {DARK_LOG2+1{1'b0}};
        else if (!dark[DARK_LOG2]) dark <= dark + 1'b1;
        lcd_bl <= !dark[DARK_LOG2];
    end
    // pipeline: 0 address, 1 RAM, 2 RAM output register, 3 products, 4 sum
    wire        on = act && h >= H_ON && h < H_ON + 800;
    wire [9:0]  hx = h - H_ON;
    reg  [11:0] a0 = 12'd0, a1 = 12'd0;
    reg  [4:0]  on_d = 5'd0, hs_d = 5'h1F;
    reg  [23:0] q0 = 24'd0, q1 = 24'd0, r0 = 24'd0, r1 = 24'd0;
    always @(posedge lclk) begin
        q0 <= ram0[a0];
        q1 <= ram1[a1];
    end
    function [9:0] times(input [7:0] v, input [2:0] n);                     // n = 0 .. 4
        times = (n[2] ? {v, 2'b00} : 10'd0) + (n[1] ? {1'b0, v, 1'b0} : 10'd0) + (n[0] ? {2'b00, v} : 10'd0);
    endfunction
    reg  [29:0] m0 = 30'd0, m1 = 30'd0;
    reg  [29:0] s;
    integer c;
    always @(posedge lclk) begin
        a0 <= {la, hx};
        a1 <= {la + 2'd1, hx};
        r0 <= q0;
        r1 <= q1;
        for (c = 0; c < 3; c = c + 1) begin
            m0[10 * c +: 10] <= times(r0[8 * c +: 8], 3'd4 - {1'b0, frac});
            m1[10 * c +: 10] <= times(r1[8 * c +: 8], {1'b0, frac});
        end
        for (c = 0; c < 3; c = c + 1) s[10 * c +: 10] = m0[10 * c +: 10] + m1[10 * c +: 10];
        on_d <= {on_d[3:0], on};
        hs_d <= {hs_d[3:0], !(h < H_SYNC)};
        lcd_data <= on_d[3] ? {s[29:25], s[19:14], s[9:5]} : 16'd0;
        lcd_de   <= on_d[3];
        lcd_hs   <= hs_d[3];
        lcd_vs   <= vs;
    end
endmodule

`default_nettype wire
