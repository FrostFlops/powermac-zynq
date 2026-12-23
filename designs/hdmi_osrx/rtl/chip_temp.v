// Temperature of the chip in degrees Celsius, from its own sensor through the XADC (default mode: it converts the
// on-chip channels by itself), read over the DRP about 190 times a second and averaged over 16 readings.
// T = code * 503.975 / 4096 - 273.15. The JTAG side of the XADC (hardware manager) stays usable beside this.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module chip_temp (
    input  wire       clk,                          // 50 MHz
    output reg  [7:0] celsius = 8'd0                // 0 until the first average, below 0 reads 0
);
    reg  [17:0] t = 18'd0;
    reg  [3:0]  n = 4'd0;
    reg  [15:0] sum = 16'd0;
    reg  [15:0] full = 16'd0;                       // 16 codes of 12 bits
    wire [25:0] prod = full * 10'd504;              // 16 * 4096 * (degrees + 273)
    wire [15:0] value;
    wire        ready;
    always @(posedge clk) begin
        t <= t + 18'd1;
        if (ready) begin
            n <= n + 4'd1;
            if (n == 4'd15) begin
                full <= sum + {4'd0, value[15:4]};
                sum  <= 16'd0;
            end else
                sum <= sum + {4'd0, value[15:4]};
        end
        celsius <= (prod[25:16] > 10'd273) ? prod[25:16] - 10'd273 : 8'd0;
    end
    XADC #(.INIT_40(16'h0000), .INIT_41(16'h0000), .INIT_42(16'h0400)) u_xadc (
        .DCLK(clk), .DEN(t == 18'd0), .DWE(1'b0), .DADDR(7'h00), .DI(16'd0), .DO(value), .DRDY(ready),
        .RESET(1'b0), .CONVST(1'b0), .CONVSTCLK(1'b0), .VP(1'b0), .VN(1'b0), .VAUXP(16'd0), .VAUXN(16'd0),
        .ALM(), .OT(), .MUXADDR(), .CHANNEL(), .EOC(), .EOS(), .BUSY(), .JTAGBUSY(), .JTAGLOCKED(), .JTAGMODIFIED()
    );
endmodule

`default_nettype wire
