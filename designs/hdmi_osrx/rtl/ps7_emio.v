// The bare PS7 cell for a PL design that is booted by the FSBL and talks to the program through the EMIO GPIOs.
// Without a PS7 cell the PS7's inputs from the PL are undriven, and the FSBL takes an interrupt just before the handoff.
// The ties are those of the processing_system7 IP: IRQF2P and
// FPGAIDLEN 0, the EMIO UART receive inputs 1. The 64 EMIO GPIOs are banks 2 and 3 of the PS GPIO controller and
// need no PS7 setting beyond the GPIO clock, which the "full" profile switches on. The output enables (EMIOGPIOTN)
// are not used: whoever takes emio_o must treat all-zero as "nothing wanted".
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module ps7_emio (
    input  wire [63:0] emio_i,
    output wire [63:0] emio_o
);
    (* DONT_TOUCH = "TRUE" *)
    PS7 u_ps7 (
        .IRQF2P(20'd0),
        .FPGAIDLEN(1'b0),
        .EMIOUART0RX(1'b1),
        .EMIOUART1RX(1'b1),
        .EMIOGPIOI(emio_i),
        .EMIOGPIOO(emio_o)
    );
endmodule

`default_nettype wire
