// Corrects whole words of one lane by the running disparity of the DVI encoder. The encoder keeps the sum of ones minus
// zeros it has sent since the last blanking near zero, and inverts a word or not depending on it; so a word with a
// wrong bit does not fit the words before and after it even where it is a valid code (most wrong words are, behind
// tmds_net). Per word there are three candidates: as decided, or with the least or the second least certain bit
// flipped, at the cost of that bit's certainty. A Viterbi search over the 9 states of the disparity (-8 .. 8) finds the
// cheapest sequence; PENALTY is the cost of a word that no candidate explains. The answer is read DEPTH words later,
// from the path that ends in the cheapest state. The bit-exact model is list_decode in gen_tmds_eq.py.
//
// Control tokens (the blanking) carry no disparity: they pass, the path before them is the cheapest one, and after
// them the disparity is 0 (the other states cost PENALTY, in case the token was a wrong word of the picture). An invalid word
// next to a token that one of the two flips turns into a token is taken as that token.
// Works on aligned words. Everything moves on ce; w_o comes DEPTH + 10 words after w_i.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module tmds_list #(
    parameter integer DEPTH = 12,
    parameter [5:0]   PENALTY = 6'd12
) (
    input  wire        clk,
    input  wire        ce,
    input  wire [9:0]  w_i,
    input  wire [39:0] mag_i,                       // 4 bits of certainty per bit
    output reg  [9:0]  w_o = 10'd0,
    output reg         changed = 1'b0               // w_o is not what came in
);
    `include "tmds_tables.vh"
    localparam [9:0] TK0 = 10'b1101010100, TK1 = 10'b0010101011, TK2 = 10'b0101010100, TK3 = 10'b1010101011;
    function is_token(input [9:0] w);
        is_token = (w == TK0) || (w == TK1) || (w == TK2) || (w == TK3);
    endfunction
    function [3:0] ones(input [9:0] w);
        ones = {3'd0, w[0]} + {3'd0, w[1]} + {3'd0, w[2]} + {3'd0, w[3]} + {3'd0, w[4]}
             + {3'd0, w[5]} + {3'd0, w[6]} + {3'd0, w[7]} + {3'd0, w[8]} + {3'd0, w[9]};
    endfunction
    // {token, valid (tokens too), allowed from a negative / zero / positive disparity, ones (its disparity / 2 + 5)}
    function [8:0] class_of(input [9:0] w);
        reg good, even;
        reg [3:0] n1;                               // ones of the encoder's word before the inversion
        begin
            good = TMDS_VALID[w] && !is_token(w);
            even = w[9] != w[8];
            n1 = ones({2'b00, w[9] ? ~w[7:0] : w[7:0]});
            class_of = {is_token(w), TMDS_VALID[w], good && ((n1 == 4'd4) ? even : ((n1 < 4'd4) == w[9])), good && even,
                        good && ((n1 == 4'd4) ? even : ((n1 > 4'd4) == w[9])), ones(w)};
        end
    endfunction

    // ---- the two least certain bits ----
    reg  [9:0]  w1 = 10'd0, w2 = 10'd0, w3 = 10'd0, w4 = 10'd0;
    reg  [39:0] m1 = 40'd0, m2 = 40'd0;
    reg  [3:0]  a2 = 4'd0, a3 = 4'd0, a4 = 4'd0, a5 = 4'd0, a6 = 4'd0, b3 = 4'd0, b4 = 4'd0, b5 = 4'd0, b6 = 4'd0;
    reg  [3:0]  ca2 = 4'd0, ca3 = 4'd0, ca4 = 4'd0, ca5 = 4'd0, ca6 = 4'd0;             // their certainties
    reg  [3:0]  cb3 = 4'd0, cb4 = 4'd0, cb5 = 4'd0, cb6 = 4'd0;
    wire [3:0]  la, lb, va, vb;
    tmds_least u_a (.mag(m1), .mask(10'd0), .at(la), .value(va));
    tmds_least u_b (.mag(m2), .mask(10'd1 << a2), .at(lb), .value(vb));
    reg  [9:0]  wa4 = 10'd0, wb4 = 10'd0, w5 = 10'd0;
    reg         near4 = 1'b0, near5 = 1'b0;         // a token before or after
    always @(posedge clk) if (ce) begin
        w1 <= w_i;  m1 <= mag_i;
        w2 <= w1;   m2 <= m1;   a2 <= la;  ca2 <= va;
        w3 <= w2;   a3 <= a2;   b3 <= lb;  ca3 <= ca2;  cb3 <= vb;
        w4 <= w3;   a4 <= a3;   b4 <= b3;  ca4 <= ca3;  cb4 <= cb3;
        wa4 <= w3 ^ (10'd1 << a3);
        wb4 <= w3 ^ (10'd1 << b3);
        near4 <= is_token(w2) || is_token(w4);
        w5 <= w4;   a5 <= a4;   b5 <= b4;  ca5 <= ca4;  cb5 <= cb4;  near5 <= near4;
    end

    // ---- what the encoder thinks of the three candidates ----
    (* rom_style = "block" *) reg [8:0] rom0 [0:1023];
    (* rom_style = "block" *) reg [8:0] roma [0:1023];
    (* rom_style = "block" *) reg [8:0] romb [0:1023];
    integer i;
    initial for (i = 0; i < 1024; i = i + 1) begin
        rom0[i] = class_of(i[9:0]);
        roma[i] = class_of(i[9:0]);
        romb[i] = class_of(i[9:0]);
    end
    reg [8:0] k0 = 9'd0, ka = 9'd0, kb = 9'd0;
    always @(posedge clk) if (ce) begin
        k0 <= rom0[w4];
        ka <= roma[wa4];
        kb <= romb[wb4];
    end
    wire mend = near5 && !k0[7] && (ka[8] || kb[8]);
    reg       tok6 = 1'b1, mend6 = 1'b0;
    reg [9:0] w6 = 10'd0;
    reg [6:0] k06 = 7'd0, ka6 = 7'd0, kb6 = 7'd0;   // {neg, zero, pos, ones}
    always @(posedge clk) if (ce) begin
        tok6  <= k0[8] || mend;
        mend6 <= mend;
        w6    <= !mend ? w5 : ka[8] ? w5 ^ (10'd1 << a5) : w5 ^ (10'd1 << b5);
        k06   <= k0[6:0];
        ka6   <= ka[6:0];
        kb6   <= kb[6:0];
        a6 <= a5;  b6 <= b5;  ca6 <= ca5;  cb6 <= cb5;
    end

    // ---- the search: one step per word. State s = disparity / 2 + 4; a word leads from s - (ones - 5) to s ----
    localparam [53:0] COST0 = {{4{PENALTY}}, 6'd0, {4{PENALTY}}};           // after a token
    reg  [53:0] cost = COST0;                       // 6 bits per state
    wire [8:0]  big;                                // cost >= 32
    reg         down = 1'b0;                        // all were, one word ago: now they are taken down by 32
    wire [53:0] old;
    wire [62:0] f0, fa, fb;                         // cost of coming from each state with each candidate; 127 = never
    wire [53:0] next;
    reg  [2*9*(DEPTH+1)-1:0] path = 0;              // [2 * (9 * age + state) +: 2]: the candidate chosen age words ago
    wire [2*9*(DEPTH+1)-1:0] pnext;
    // the cheapest state, the first of equals
    function [9:0] less(input [9:0] x, input [9:0] y);                      // {cost, state}, x the lower state
        less = (y[9:4] < x[9:4]) ? y : x;
    endfunction
    wire [9:0] b01 = less({cost[5:0], 4'd0}, {cost[11:6], 4'd1}), b23 = less({cost[17:12], 4'd2}, {cost[23:18], 4'd3});
    wire [9:0] b45 = less({cost[29:24], 4'd4}, {cost[35:30], 4'd5}), b67 = less({cost[41:36], 4'd6}, {cost[47:42], 4'd7});
    wire [9:0] best = less(less(less(b01, b23), less(b45, b67)), {cost[53:48], 4'd8});
    genvar s, d;
    generate
        for (s = 0; s < 9; s = s + 1) begin : g_s
            wire [3:0] S = s;
            assign big[s] = cost[6 * s + 5];
            assign old[6 * s +: 6] = {cost[6 * s + 5] && !down, cost[6 * s +: 5]};
            localparam integer C = (s < 4) ? 6 : (s == 4) ? 5 : 4;
            assign f0[7 * s +: 7] = k06[C] ? {1'b0, old[6 * s +: 6]} : 7'd127;
            assign fa[7 * s +: 7] = ka6[C] ? {1'b0, old[6 * s +: 6]} + {3'd0, ca6} : 7'd127;
            assign fb[7 * s +: 7] = kb6[C] ? {1'b0, old[6 * s +: 6]} + {3'd0, cb6} : 7'd127;
            // the state before: s + 5 - ones, outside 0 .. 8: never
            wire [4:0] p0 = {1'b0, S} + 5'd5 - {1'b0, k06[3:0]};
            wire [4:0] pa = {1'b0, S} + 5'd5 - {1'b0, ka6[3:0]};
            wire [4:0] pb = {1'b0, S} + 5'd5 - {1'b0, kb6[3:0]};
            wire [6:0] v0 = (p0 > 5'd8) ? 7'd127 : f0[7 * p0[3:0] +: 7];
            wire [6:0] va_ = (pa > 5'd8) ? 7'd127 : fa[7 * pa[3:0] +: 7];
            wire [6:0] vb_ = (pb > 5'd8) ? 7'd127 : fb[7 * pb[3:0] +: 7];
            wire [6:0] stay = {1'b0, old[6 * s +: 6]} + {1'b0, PENALTY};
            wire       first = v0 <= stay;
            wire       second = vb_ < va_;
            wire [6:0] x0 = first ? v0 : stay;
            wire [6:0] x1 = second ? vb_ : va_;
            wire       flip = x1 < x0;
            wire [6:0] x = flip ? x1 : x0;
            // the decisions are registered before they move the paths: nothing of the cost loop waits for that
            reg  [3:0] from = 4'd0;
            reg  [1:0] pick = 2'd0;
            wire [3:0] from_n = tok6 ? best[3:0] : flip ? (second ? pb[3:0] : pa[3:0]) : first ? p0[3:0] : S;
            assign next[6 * s +: 6] = tok6 ? COST0[6 * s +: 6] : x[6] ? 6'd63 : x[5:0];
            always @(posedge clk) if (ce) begin
                from <= from_n;
                pick <= (tok6 || !flip) ? 2'd0 : second ? 2'd2 : 2'd1;
            end
            assign pnext[2 * s +: 2] = pick;
            for (d = 1; d <= DEPTH; d = d + 1) begin : g_d
                wire [17:0] row = path[18 * (d - 1) +: 18];
                assign pnext[18 * d + 2 * s +: 2] = row[2 * from +: 2];
            end
        end
    endgenerate
    always @(posedge clk) if (ce) begin
        cost <= next;
        down <= (&big) && !down && !tok6;
        path <= pnext;
    end

    // ---- the word DEPTH steps back ----
    wire [18:0] di = {mend6, b6, a6, w6};
    wire [18:0] dq;
    generate
        for (s = 0; s < 19; s = s + 1) begin : g_w
            reg [DEPTH+2:0] r = {DEPTH+3{1'b0}};
            always @(posedge clk) if (ce) r <= {r[DEPTH+1:0], di[s]};
            assign dq[s] = r[DEPTH+2];
        end
    endgenerate
    reg  [17:0] row = 18'd0;                        // the choices of all paths DEPTH words ago, and the cheapest path
    reg  [3:0]  end_ = 4'd0, end1 = 4'd0;
    wire [1:0]  ch = row[2 * end_ +: 2];
    always @(posedge clk) if (ce) begin
        row  <= path[18 * DEPTH +: 18];
        end1 <= best[3:0];
        end_ <= end1;
        w_o <= dq[9:0] ^ ((ch == 2'd1) ? (10'd1 << dq[13:10]) : 10'd0) ^ ((ch == 2'd2) ? (10'd1 << dq[17:14]) : 10'd0);
        changed <= dq[18] || (ch != 2'd0);
    end
endmodule

`default_nettype wire
