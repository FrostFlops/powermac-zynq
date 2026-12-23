// The least certain bit of a word: at = its number, value = its certainty (0 .. 15). Of equals the first one counts.
// Bits in mask are left out (at least one must remain). Combinational.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_least (
    input  wire [39:0] mag,                         // 4 bits per bit, bit 0 in the low bits
    input  wire [9:0]  mask,
    output wire [3:0]  at,
    output wire [3:0]  value
);
    wire [8:0] v [0:18];                            // {left out, certainty, number}; 10 leaves, then the winners
    genvar i;
    generate
        for (i = 0; i < 10; i = i + 1) begin : g_leaf
            localparam [3:0] NO = i;
            assign v[i] = {mask[i], mag[4 * i +: 4], NO};
        end
    endgenerate
    // the first of a pair has the lower number: it wins a draw
    assign v[10] = (v[1][8:4] < v[0][8:4]) ? v[1] : v[0];
    assign v[11] = (v[3][8:4] < v[2][8:4]) ? v[3] : v[2];
    assign v[12] = (v[5][8:4] < v[4][8:4]) ? v[5] : v[4];
    assign v[13] = (v[7][8:4] < v[6][8:4]) ? v[7] : v[6];
    assign v[14] = (v[9][8:4] < v[8][8:4]) ? v[9] : v[8];
    assign v[15] = (v[11][8:4] < v[10][8:4]) ? v[11] : v[10];
    assign v[16] = (v[13][8:4] < v[12][8:4]) ? v[13] : v[12];
    assign v[17] = (v[16][8:4] < v[15][8:4]) ? v[16] : v[15];
    assign v[18] = (v[14][8:4] < v[17][8:4]) ? v[14] : v[17];
    assign at = v[18][3:0];
    assign value = v[18][7:4];
endmodule

`default_nettype wire
