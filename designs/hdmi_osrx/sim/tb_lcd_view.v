// lcd_view: two sources, 800x600 (1040 x 667, shrunk to 480 lines) and 640x480 (864 x 525, one to one), at 51.46
// and 30.24 million pixels per second on a 75 MHz clock, against a 40 MHz panel clock: every pixel of a frame, its place, 480
// lines of 800, the spacing of the lines, one vertical sync per frame, and the backlight. In both, de drops out for 10
// pixels in line 100 and in the last line, and the measured line length is wrong for one frame: only the missing pixels
// may be black. Beside 640 columns the panel must be black. A module of tb_osrx.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
module tb_lcd_view (
    output reg        done = 1'b0,
    output reg [31:0] checked = 32'd0,
    output reg [31:0] bad = 32'd0
);
    reg pclk = 1'b0, lclk = 1'b0;
    always #6.666 pclk = ~pclk;
    always #12.5 lclk = ~lclk;
    integer HT = 1040, HA = 800, VT = 667, VA = 600;
    reg [15:0] acc = 16'd0;
    reg [16:0] rate = 17'd44964;                    // 51.456 / 75
    integer    space = 1010;                        // panel clocks from line to line
    reg        ce = 1'b0, de = 1'b0, src = 1'b1;
    integer    x = 0, y = 0, fr = 0;
    reg [7:0]  r = 0, g = 0, b = 0;
    function [23:0] pix(input integer px, input integer py);
        pix = {px[7:0] ^ {py[3:0], 4'd0}, py[7:0] + px[9:2], px[5:0] + py[9:0] * 8'd37};
    endfunction
    always @(posedge pclk) begin
        {ce, acc} <= {1'b0, acc} + rate;
        if (ce) begin
            // values change after the strobe that used them
            if (x == HT - 1) begin
                x <= 0;
                if (y == VT - 1) begin y <= 0; fr <= fr + 1; end else y <= y + 1;
            end else x <= x + 1;
        end
    end
    function [23:0] shown(input integer px, input integer py);  // what the source sent there
        shown = (px >= HA || ((py == 100 || py == VA - 1) && px >= 300 && px < 310)) ? 24'd0 : pix(px, py);
    endfunction
    always @* begin
        de = src && x < HA && y < VA && !((y == 100 || y == VA - 1) && x >= 300 && x < 310);
        {r, g, b} = de ? pix(x, y) : 24'h123456;
    end
    wire hs, vs, lde, bl;
    wire [15:0] d;
    reg [15:0] hper = 16'd1040, vact = 16'd600;
    lcd_view #(.DARK_LOG2(20)) dut (.pclk(pclk), .ce(ce), .de(de), .red(r), .green(g), .blue(b), .h_period((fr % 4 == 3) ? 16'd375 : hper),
        .v_active(vact), .lclk(lclk), .lcd_hs(hs), .lcd_vs(vs), .lcd_de(lde), .lcd_data(d), .lcd_bl(bl));

    integer lx = 0, ly = 0, clocks = 0, lines = 0, vsn = 0, last = 0, n, f, c;
    reg     lde_q = 1'b0, vs_q = 1'b1, hs_q = 1'b1, armed = 1'b0;
    reg [23:0] p0, p1;
    reg [7:0]  w;
    reg [15:0] want;
    task fault(input [255:0] what, input integer got, input integer exp);
        begin
            bad = bad + 1;
            if (bad < 8) $display("lcd_view: %0s: %0d, expected %0d (line %0d, column %0d)", what, got, exp, ly, lx);
        end
    endtask
    always @(posedge lclk) begin
        lde_q <= lde; vs_q <= vs; hs_q <= hs;
        clocks <= clocks + 1;
        if (hs_q && !hs) begin                      // panel lines are 5/4 or 1 source lines apart
            if (armed && last != 0 && ly > 1 && ly < 479 && (clocks - last < space - 4 || clocks - last > space + 4))
                fault("line spacing", clocks - last, space);
            last <= clocks;
        end
        if (vs_q && !vs) begin
            if (armed) begin
                if (ly != 480) fault("lines", ly, 480);
                lines <= lines + 1;
            end
            ly <= 0;
        end else if (lde_q && !lde) begin
            if (armed && lx != 800) fault("columns", lx, 800);
            ly <= ly + 1;
        end
        if (lde) begin
            lx <= lde_q ? lx + 1 : 1;
            c = lde_q ? lx : 0;
            if (armed) begin
                n = (vact > 480) ? (5 * ly) / 4 : ly;
                f = (vact > 480) ? (5 * ly) % 4 : 0;
                p0 = shown(c, n); p1 = shown(c, n + 1);
                w = ((4 - f) * p0[23:16] + f * p1[23:16]) / 4; want[15:11] = w[7:3];
                w = ((4 - f) * p0[15:8] + f * p1[15:8]) / 4;   want[10:5] = w[7:2];
                w = ((4 - f) * p0[7:0] + f * p1[7:0]) / 4;     want[4:0] = w[7:3];
                checked = checked + 1;
                if (d !== want) fault("pixel", d, want);
            end
        end
    end
    initial begin
        wait (fr == 3);                             // two frames that agree, then one with the wrong length
        wait (vs); wait (!vs);
        @(posedge vs); @(posedge lclk);
        armed = 1'b1;
        wait (lines == 1);
        armed = 1'b0;
        if (!bl) fault("backlight", bl, 1);
        // the other source
        @(negedge pclk); src = 1'b0; HT = 864; HA = 640; VT = 525; VA = 480; hper = 16'd864; vact = 16'd480; x = 0; y = 480;
        rate = 17'd26424; space = 1143;
        #300000 src = 1'b1;
        wait (fr == 7); wait (vs); wait (!vs); @(posedge vs); @(posedge lclk);
        armed = 1'b1;
        wait (lines == 2);
        armed = 1'b0;
        // no source: dark after 2^20 panel clocks
        src = 1'b0;
        #45_000_000;
        if (bl) fault("backlight without a source", bl, 0);
        done = 1'b1;
    end
endmodule
