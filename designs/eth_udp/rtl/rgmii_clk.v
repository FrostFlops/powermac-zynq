// 125 MHz system clock for the RGMII port: the PHY's receive clock through the clk_eth MMCM,
// phase-shifted so that its rising edge samples the receive data (see ip/clk_eth.tcl and xdc/rgmii.xdc).
//
// The receive clock exists only while there is a 1000 Mbit/s link: it stops or changes frequency when the cable is
// pulled, the other end restarts or the link comes up at 100/10 Mbit/s. An MMCM that has lost its input does not
// reliably lock again by itself, so a watchdog on the free-running 50 MHz board clock resets it whenever it has
// been unlocked for WAIT clocks (1 ms), and keeps doing so until it locks.
// rst is synchronous to clk and stays high until a few clocks after the MMCM has locked.
`timescale 1ns / 1ps
module rgmii_clk #(
    parameter integer WAIT  = 50_000,       // clk50 clocks without lock before a reset (1 ms)
    parameter integer PULSE = 100           // length of the reset pulse (2 us)
) (
    input  wire clk50,
    input  wire rgmii_rxc,
    output wire clk,
    output wire locked,
    output wire rst,
    output reg  [7:0] relocks = 8'd0        // number of resets issued (wraps), for the status
);
    reg mmcm_rst = 1'b0;
    clk_eth u_clk (.clk_in1(rgmii_rxc), .reset(mmcm_rst), .clk_out1(clk), .locked(locked));

    (* ASYNC_REG = "TRUE" *) reg lock_s1 = 1'b0, lock_s2 = 1'b0;
    reg [17:0] wait_cnt = 18'd0;
    always @(posedge clk50) begin
        lock_s1 <= locked;
        lock_s2 <= lock_s1;
        if (lock_s2) begin
            wait_cnt <= 18'd0;
            mmcm_rst <= 1'b0;
        end else if (wait_cnt == WAIT + PULSE - 1) begin
            wait_cnt <= 18'd0;                  // pulse over: give it another WAIT to lock
            mmcm_rst <= 1'b0;
        end else begin
            wait_cnt <= wait_cnt + 18'd1;
            if (wait_cnt == WAIT - 1) relocks <= relocks + 8'd1;
            mmcm_rst <= (wait_cnt >= WAIT - 1);
        end
    end

    reg [3:0] rst_sync = 4'hF;
    always @(posedge clk or negedge locked) begin
        if (!locked) rst_sync <= 4'hF;
        else         rst_sync <= {rst_sync[2:0], 1'b0};
    end
    assign rst = rst_sync[3];
endmodule
