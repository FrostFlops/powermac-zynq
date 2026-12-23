// Dual-clock FIFO with Gray-coded pointers. Read is synchronous: rd_en in one clock, dout in the next.
// wr_count never reports fewer words than are stored and rd_count never reports more, so "enough room" and
// "enough data" decisions made from them are safe. No reset: both sides start empty at configuration.
`timescale 1ns / 1ps
module async_fifo #(
    parameter integer WIDTH = 8,
    parameter integer AW = 13               // depth = 2**AW words
) (
    input  wire             wclk,
    input  wire             wr_en,          // ignored while full
    input  wire [WIDTH-1:0] din,
    output wire             full,
    output wire [AW:0]      wr_count,
    input  wire             rclk,
    input  wire             rd_en,          // ignored while empty
    output reg  [WIDTH-1:0] dout = {WIDTH{1'b0}},
    output wire             empty,
    output wire [AW:0]      rd_count
);
    function [AW:0] gray2bin(input [AW:0] g);
        integer i;
        reg [AW:0] b;
        begin
            b[AW] = g[AW];
            for (i = AW - 1; i >= 0; i = i - 1) b[i] = b[i + 1] ^ g[i];
            gray2bin = b;
        end
    endfunction

    (* ram_style = "block" *) reg [WIDTH-1:0] mem [0:(1 << AW) - 1];

    reg [AW:0] wbin = 0, wgray = 0, rbin = 0, rgray = 0;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] rgray_w1 = 0, rgray_w2 = 0;
    (* ASYNC_REG = "TRUE" *) reg [AW:0] wgray_r1 = 0, wgray_r2 = 0;
    reg [AW:0] rbin_w = 0, wbin_r = 0;      // the other side's pointer, in binary, one clock later

    wire [AW:0] wnext = wbin + 1'b1;
    wire [AW:0] rnext = rbin + 1'b1;

    always @(posedge wclk) begin
        rgray_w1 <= rgray;
        rgray_w2 <= rgray_w1;
        rbin_w   <= gray2bin(rgray_w2);
        if (wr_en && !full) begin
            mem[wbin[AW-1:0]] <= din;
            wbin  <= wnext;
            wgray <= wnext ^ (wnext >> 1);
        end
    end
    assign wr_count = wbin - rbin_w;
    assign full     = wr_count[AW];

    always @(posedge rclk) begin
        wgray_r1 <= wgray;
        wgray_r2 <= wgray_r1;
        wbin_r   <= gray2bin(wgray_r2);
        if (rd_en && !empty) begin
            dout  <= mem[rbin[AW-1:0]];
            rbin  <= rnext;
            rgray <= rnext ^ (rnext >> 1);
        end
    end
    assign rd_count = wbin_r - rbin;
    assign empty    = (rd_count == 0);
endmodule
