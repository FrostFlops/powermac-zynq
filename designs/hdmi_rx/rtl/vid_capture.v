// Decoded video to two FIFOs: pixels as RGB565 words, and one descriptor
// per segment of a line. Runs on the receiver's pixel clock and needs only de: a frame starts at the first line
// of de after more than FRAME_GAP pixel clocks without de (longer than any horizontal blanking, shorter than a
// vertical blanking of three lines; an absolute limit, so a glitched line cannot fake a frame; the sync lane is
// not needed). A line is cut
// into segments of SEG_PX pixels (the rest of a line makes a shorter last segment); a descriptor
// {frame[7:0], line[11:0], byte offset[11:0], byte length[10:0]} is written when a segment is complete, so the
// reader always finds its words already in the data FIFO. One frame in every `divider` frames is taken, and only
// while enable is high; a segment is taken only if both FIFOs have room for all of it, otherwise it is counted in
// drops. Word = {R[7:3], G[7:2], B[7:3]}, sent low byte first. Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module vid_capture #(
    parameter integer SEG_PX = 648,                 // 1296 bytes per packet
    parameter integer DATA_AW = 12,
    parameter integer FRAME_GAP = 2048
) (
    input  wire        pclk,
    input  wire        ce,                          // a new pixel
    input  wire        de,
    input  wire [7:0]  red,
    input  wire [7:0]  green,
    input  wire [7:0]  blue,
    input  wire        enable,                      // asynchronous level
    input  wire [3:0]  divider,                     // asynchronous, quasi-static: 0 and 1 both mean every frame
    output reg         d_wr = 1'b0,
    output reg  [15:0] d_din = 16'd0,
    input  wire [DATA_AW:0] d_count,
    output reg         s_wr = 1'b0,
    output reg  [42:0] s_din = 43'd0,
    input  wire        s_full,
    output reg  [15:0] drops = 16'd0
);
    (* ASYNC_REG = "TRUE" *) reg en1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg en2 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg [3:0] dv1 = 4'd0;
    (* ASYNC_REG = "TRUE" *) reg [3:0] dv2 = 4'd0;
    reg        de_q = 1'b0;
    reg [15:0] lowrun = 16'd0;                      // pixel clocks since de was last high
    reg [7:0]  frame = 8'd0;
    reg [3:0]  fcnt = 4'd0;
    reg        active = 1'b0;
    reg [11:0] line = 12'd0;
    reg [11:0] seg_off = 12'd0;                     // bytes
    reg [9:0]  seg_x = 10'd0;                       // pixels in the current segment
    reg        take = 1'b0;
    localparam [10:0] SEG_BYTES = 2 * SEG_PX;

    wire rise = de && !de_q;
    wire fstart = rise && (lowrun > FRAME_GAP);
    wire act_now = fstart ? (en2 && fcnt == 4'd0) : active;    // this frame is taken
    wire room = (d_count + SEG_PX + 4 < (1 << DATA_AW)) && !s_full;
    wire seg_first = de && (seg_x == 10'd0);
    wire take_now = seg_first ? (act_now && room) : take;

    always @(posedge pclk) begin
        en1 <= enable;
        en2 <= en1;
        dv1 <= divider;
        dv2 <= dv1;
        d_wr <= 1'b0;
        s_wr <= 1'b0;
        if (ce) begin
        de_q <= de;
        if (de)
            lowrun <= 16'd0;
        else if (lowrun != 16'hFFFF)
            lowrun <= lowrun + 16'd1;
        if (fstart) begin
            frame <= frame + 8'd1;
            active <= act_now;
            fcnt <= (fcnt + 4'd1 >= dv2) ? 4'd0 : fcnt + 4'd1;
            line <= 12'd0;
        end
        if (de) begin
            if (seg_first) take <= act_now && room;
            if (take_now) begin
                d_wr <= 1'b1;
                d_din <= {red[7:3], green[7:2], blue[7:3]};
            end
            if (seg_x == SEG_PX - 1) begin
                seg_x <= 10'd0;
                seg_off <= seg_off + SEG_BYTES;
                if (take_now) begin
                    s_wr <= 1'b1;
                    s_din <= {frame, line, seg_off, SEG_BYTES};
                end else if (act_now) drops <= drops + 16'd1;
            end else
                seg_x <= seg_x + 10'd1;
        end else if (de_q) begin                    // the line has ended
            seg_x <= 10'd0;
            seg_off <= 12'd0;
            line <= line + 12'd1;
            if (seg_x != 10'd0) begin               // a shorter last segment
                if (take) begin
                    s_wr <= 1'b1;
                    s_din <= {frame, line, seg_off, seg_x, 1'b0};
                end else if (active) drops <= drops + 16'd1;
            end
        end
        end
    end
endmodule

`default_nettype wire
