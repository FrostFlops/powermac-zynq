// Notices that the receiver has settled on a wrong phase and has it search again. The lanes are aligned once, by a
// sweep over 32 phases; a sweep that runs while the source's clock is still disturbed (power-up of the board or of
// the converter) can pick a phase at the edge of the eye, and nothing in the receiver questions it afterwards: on
// 2026-12-21, first boot from flash, phases 30/31/31 instead of 23/18/18, "aligned", and pictures of 54 x 24 or
// 37 x 1031 pixels until a realign by hand.
// A frame counts as good when it has MIN_LINES lines or more, MIN_PIXELS pixels per line or more and as many lines as
// the frame before it. After WINDOW clocks with a stable front end and fewer than MIN_FRAMES good frames, realign
// goes high for 16 clocks and the next window begins (the aligner looks at its start input only on clocks with a new
// word, one in three at a 25 MHz pixel clock: a single clock would often be missed). Time without a stable clock does not count: with no source nothing happens.
// The size of the picture does not tell a good phase from a poor one. A sweep that ended while the source was still
// settling (converter plugged in, mode changed: 2026-12-22, phases 25/29/29 instead of 22/21/22, an eye of two phases,
// ten times the speckle) is therefore repeated once: SETTLED windows with good frames after the clock was gone for LOST
// clocks or more, or after a realign because of bad frames. And while narrow says that a lane has next to no eye, it
// is repeated after every good window, at most TRIES times until the clock is lost again.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module vid_watch #(
    parameter integer WINDOW     = 67_108_864,      // 0.89 s at 75 MHz: about 66 frames at 74 Hz
    parameter integer MIN_FRAMES = 8,
    parameter integer MIN_LINES  = 200,
    parameter integer MIN_PIXELS = 300,
    parameter integer LOST       = 1_048_576,       // 14 ms
    parameter integer SETTLED    = 2,
    parameter integer TRIES      = 5
) (
    input  wire        clk,
    input  wire        stable,                      // any clock domain
    input  wire        restart,                     // somebody else started a sweep: a new window
    input  wire        narrow,                      // clk: a lane was aligned to an eye of hardly any width
    input  wire        frame_tick,                  // from vid_measure, with the values below
    input  wire [15:0] h_active,
    input  wire [15:0] v_active,
    output reg         realign = 1'b0,
    output reg  [7:0]  count = 8'd0                 // realigns so far, stops at 255
);
    (* ASYNC_REG = "TRUE" *) reg s1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg s2 = 1'b0;
    reg [26:0] t = 27'd0;
    reg [15:0] last_v = 16'd0;
    reg [3:0]  good = 4'd0;
    reg [3:0]  hold = 4'd0;
    reg [20:0] gone = 21'd0;                        // clocks without a stable clock (stops at LOST)
    reg [1:0]  settle = SETTLED;                    // good windows until the sweep is repeated; 0: it has been
    reg [2:0]  tries = 3'd0;
    wire       bad   = good < MIN_FRAMES;
    wire       again = settle == 2'd1 || (settle == 2'd0 && narrow && tries != TRIES);
    always @(posedge clk) begin
        s1 <= stable;
        s2 <= s1;
        if (hold != 4'd0) hold <= hold - 4'd1;
        else              realign <= 1'b0;
        if (frame_tick) begin
            last_v <= v_active;
            if (v_active == last_v && v_active >= MIN_LINES && h_active >= MIN_PIXELS && good != 4'd15)
                good <= good + 4'd1;
        end
        if (restart) begin
            t    <= 27'd0;
            good <= 4'd0;
        end else if (t == WINDOW - 1) begin
            t    <= 27'd0;
            good <= 4'd0;
            if (bad) settle <= SETTLED;
            else if (settle != 2'd0) settle <= settle - 2'd1;
            else if (again) tries <= tries + 3'd1;
            if (bad || again) begin
                realign <= 1'b1;
                hold    <= 4'd15;
                if (count != 8'd255) count <= count + 8'd1;
            end
        end else if (s2)
            t <= t + 27'd1;
        if (s2) gone <= 21'd0;
        else if (gone != LOST) gone <= gone + 21'd1;
        else begin
            settle <= SETTLED;
            tries  <= 3'd0;
        end
    end
endmodule

`default_nettype wire
