// Error concealment for a marginal link: a colour whose TMDS word was invalid (lane_valid = 0) is replaced by the
// same colour of the previous pixel. Word errors on such a link are mostly single bit flips, and nearly all of
// them give an invalid word, so the flag finds them; a flip in bit 8 or 9 inverts the whole colour value, which is
// what makes the speckle. One register stage on the pixel strobe: everything comes out one pixel later.
// Lanes: 0 blue, 1 green, 2 red. Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module vid_conceal (
    input  wire       clk,
    input  wire       ce,                           // pixel strobe
    input  wire       de,
    input  wire [7:0] red,
    input  wire [7:0] green,
    input  wire [7:0] blue,
    input  wire [2:0] valid,                        // per lane
    output reg        de_o = 1'b0,
    output reg  [7:0] red_o = 8'd0,
    output reg  [7:0] green_o = 8'd0,
    output reg  [7:0] blue_o = 8'd0,
    output reg  [31:0] replaced = 32'd0             // colours replaced (counts while de)
);
    always @(posedge clk) if (ce) begin
        de_o <= de;
        if (valid[2] || !de) red_o   <= red;
        if (valid[1] || !de) green_o <= green;
        if (valid[0] || !de) blue_o  <= blue;
        if (de) replaced <= replaced + {30'd0, !valid[0]} + {30'd0, !valid[1]} + {30'd0, !valid[2]};
    end
endmodule

`default_nettype wire
