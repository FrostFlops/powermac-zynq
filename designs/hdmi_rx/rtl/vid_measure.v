// Video timing as received, in pixels and lines, latched once per frame (frame_tick). Two views: from de
// alone (works without the sync lane) and from hs / vs. A frame starts at the first line of de after more than
// FRAME_GAP pixel clocks without de (an absolute limit, so a glitched line cannot fake a frame).
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module vid_measure #(
    parameter integer FRAME_GAP = 2048
) (
    input  wire        clk,
    input  wire        ce,                          // a new pixel
    input  wire        de,
    input  wire        hs,
    input  wire        vs,
    output reg         frame_tick = 1'b0,           // one pulse when the values below change
    output reg  [15:0] h_period = 16'd0,            // de rise to de rise within a frame (= total pixels per line)
    output reg  [15:0] h_active = 16'd0,            // de high per line
    output reg  [15:0] v_active = 16'd0,            // lines with de per frame
    output reg  [31:0] frame_clocks = 32'd0,        // first de of one frame to the first de of the next
    output reg  [15:0] hs_period = 16'd0,           // hs rise to hs rise
    output reg  [15:0] hs_high = 16'd0,             // hs high per line
    output reg  [31:0] vs_period = 32'd0,           // vs rise to vs rise, in pixel clocks
    output reg  [31:0] vs_high = 32'd0,             // vs high, in pixel clocks
    output reg  [15:0] frames = 16'd0
);
    reg de_q = 1'b0, hs_q = 1'b0, vs_q = 1'b0;
    reg [15:0] since_rise = 16'd0, run = 16'd0, lines = 16'd0, line_p = 16'd0, line_a = 16'd0;
    reg [31:0] since_frame = 32'd0;
    reg [15:0] hs_cnt = 16'd0, hs_hi_cnt = 16'd0, hs_p = 16'd0, hs_h = 16'd0;
    reg [31:0] vs_cnt = 32'd0, vs_hi_cnt = 32'd0, vs_p = 32'd0, vs_h = 32'd0;
    reg        seen = 1'b0;
    reg [15:0] lowrun = 16'd0;
    always @(posedge clk) begin
        frame_tick <= 1'b0;
        if (ce) begin
        de_q <= de;
        hs_q <= hs;
        vs_q <= vs;
        since_rise <= (since_rise == 16'hFFFF) ? since_rise : since_rise + 16'd1;
        since_frame <= since_frame + 32'd1;
        if (de) run <= run + 16'd1;
        if (de)
            lowrun <= 16'd0;
        else if (lowrun != 16'hFFFF)
            lowrun <= lowrun + 16'd1;
        if (!de && de_q) line_a <= run;
        if (de && !de_q) begin
            run <= 16'd1;
            since_rise <= 16'd1;
            if (lowrun > FRAME_GAP) begin           // a vertical blanking lies behind: this line starts a frame
                if (seen) begin
                    v_active <= lines;
                    frame_clocks <= since_frame;
                    h_period <= line_p;
                    h_active <= line_a;
                    hs_period <= hs_p;
                    hs_high <= hs_h;
                    vs_period <= vs_p;
                    vs_high <= vs_h;
                    frames <= frames + 16'd1;
                    frame_tick <= 1'b1;
                end
                seen <= 1'b1;
                since_frame <= 32'd1;
                lines <= 16'd1;
            end else begin
                if (since_rise < 16'hFFFF) line_p <= since_rise;
                lines <= lines + 16'd1;
            end
        end
        // hs / vs
        hs_cnt <= hs_cnt + 16'd1;
        if (hs) hs_hi_cnt <= hs_hi_cnt + 16'd1;
        if (hs && !hs_q) begin
            hs_p <= hs_cnt;
            hs_h <= hs_hi_cnt;
            hs_cnt <= 16'd1;
            hs_hi_cnt <= 16'd1;
        end
        vs_cnt <= vs_cnt + 32'd1;
        if (vs) vs_hi_cnt <= vs_hi_cnt + 32'd1;
        if (vs && !vs_q) begin
            vs_p <= vs_cnt;
            vs_h <= vs_hi_cnt;
            vs_cnt <= 32'd1;
            vs_hi_cnt <= 32'd1;
        end
        end
    end
endmodule

`default_nettype wire
