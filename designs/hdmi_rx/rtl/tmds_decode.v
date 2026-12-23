// TMDS word decoder (DVI 1.0): control tokens give the two control bits and de = 0, any other word is video
// data. One register stage. valid = 0 flags a word that cannot appear on a link (TMDS_VALID, gen_tmds_tables.py).
// Word bit 0 is the first bit on the wire. Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_decode (
    input  wire       clk,
    input  wire       ce,                          // a new word
    input  wire [9:0] word,
    output reg        de = 1'b0,
    output reg  [1:0] ctl = 2'b00,                  // {c1, c0} while de = 0
    output reg  [7:0] data = 8'd0,
    output reg        valid = 1'b0
);
`include "tmds_tables.vh"
    wire [7:0] d = word[9] ? ~word[7:0] : word[7:0];
    wire [7:0] v;
    assign v[0] = d[0];
    genvar i;
    generate
        for (i = 1; i < 8; i = i + 1) begin : g_bit
            assign v[i] = word[8] ? (d[i] ^ d[i - 1]) : ~(d[i] ^ d[i - 1]);
        end
    endgenerate

    always @(posedge clk) if (ce) begin
        valid <= TMDS_VALID[word];
        case (word)
            10'b1101010100: begin de <= 1'b0; ctl <= 2'b00; end
            10'b0010101011: begin de <= 1'b0; ctl <= 2'b01; end
            10'b0101010100: begin de <= 1'b0; ctl <= 2'b10; end
            10'b1010101011: begin de <= 1'b0; ctl <= 2'b11; end
            default: begin de <= 1'b1; data <= v; end
        endcase
    end
endmodule

`default_nettype wire
