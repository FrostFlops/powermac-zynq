// Moves a wide value that changes rarely to another clock domain: on tick the source copies it into a shadow
// register and flips a toggle; the destination sees the toggle through two flops and copies the shadow, which
// stays unchanged until the next tick. Ticks must be further apart than a few destination clocks.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module cdc_bundle #(
    parameter integer W = 32
) (
    input  wire         src_clk,
    input  wire         tick,
    input  wire [W-1:0] din,
    input  wire         dst_clk,
    output reg  [W-1:0] dout = {W{1'b0}},
    output reg          updated = 1'b0              // one dst_clk pulse per copy
);
    reg [W-1:0] shadow = {W{1'b0}};
    reg         tog = 1'b0;
    always @(posedge src_clk)
        if (tick) begin
            shadow <= din;
            tog <= ~tog;
        end
    (* ASYNC_REG = "TRUE" *) reg t1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg t2 = 1'b0;
    reg t3 = 1'b0;
    always @(posedge dst_clk) begin
        t1 <= tog;
        t2 <= t1;
        t3 <= t2;
        updated <= (t2 != t3);
        if (t2 != t3)
            dout <= shadow;
    end
endmodule

`default_nettype wire
