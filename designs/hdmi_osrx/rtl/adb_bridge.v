// Between the PL Ethernet port, the PS and the ADB line of the Power Mac: hands the PC's ADB frames (UDP command 16,
// hdmi_eth.v) to the program on the PS, sends the program's answers back, and gives it the ADB data and PSW pins.
// The PS side is the 64 EMIO GPIOs of the bare PS7 cell (ps7_emio.v), so no block design and no AXI port is needed;
// the program is designs/osrx_boot (src/adb_zynq.c), the ADB protocol itself runs there.
//
// Everything towards the PS runs on the 50 MHz board clock, not on the Ethernet clock: that one stops with the
// cable, and the Mac's bus must be served without it.
//
// To the PS (emio_i; the PS samples them on its own clock):
//   31:0   first word of the frame: command argument      47:32  second word: the command's 16-bit size field
//   48     flips when a new frame is there (compare with the last one taken)
//   49     ADB line, filtered (1 = high)                   50     PSW line, filtered
//   51     the last ADB low was cut short by the guard below (until the next low)
//   52     echo of emio_o[35], 53 echo of emio_o[36]: the word / the answer has been taken
//   54     bit emio_o[43:41] of the chip temperature (whole degrees; taken over while bit 0 is asked for)
//   55     zero    63:56  8'hA1, so the program can tell that this design is in the PL
// From the PS (emio_o; zero at reset and before the FSBL enables the level shifters):
//   31:0   data word    34:32  its index (0 = first 4 bytes of the answer)
//   35     flip: store the word     36  flip: send the 8 stored words to the sender of the frame shown now
//   37     set equal to emio_i[48] when a frame has been taken and answered
//   38     pull the ADB line low    39  pull PSW low
//   40     too hot: switch the receiver off (cool)    43:41  number of the temperature bit wanted
//   63:48  must read 16'hADB1 or neither line is pulled and the receiver stays on
// Data must be written before the flip that announces it, in a separate write. The next frame is shown FRAME_GAP
// clocks after the last one was taken at the earliest: by then its answer has left, or at least its content has been
// sampled by the transmitter (hdmi_eth.v, 2 x HOLD), so an answer always goes to the right sender with its own words.
//
// Guard: a device never holds the ADB line longer than its 260 us service request, so a low of more than ADB_MAX
// clocks is let go until the program releases it: a program that hangs cannot block the bus. PSW after PSW_MAX.
// The pins are open drain (low or released): a BSS138-type level shifter sits between them and the 5 V lines.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module adb_bridge #(
    parameter integer ADB_MAX = 20_000,             // 400 us
    parameter integer PSW_MAX = 350_000_000,        // 7 s (the program lets go after 6)
    parameter integer FRAME_GAP = 2200,             // 44 us
    parameter integer FILTER  = 16                  // a level counts after this many equal samples (0.32 us)
) (
    input  wire         eclk,                       // 125 MHz Ethernet clock
    input  wire         frame_valid,                // one clock per frame
    input  wire [47:0]  frame,                      // {argument, size}
    input  wire [95:0]  frame_from,                 // its sender
    output wire         reply_req,                  // one clock: reply_ext and reply_to are new, send it
    output wire [255:0] reply_ext,
    output wire [95:0]  reply_to,
    input  wire         clk50,
    output wire [63:0]  emio_i,
    input  wire [63:0]  emio_o,
    input  wire [7:0]   temp_c,                     // clk50
    output wire         cool,                       // clk50
    input  wire         adb_in,
    output reg          adb_low = 1'b0,
    input  wire         psw_in,
    output reg          psw_low = 1'b0
);
    // ---- frames to the PS: FIFO across the clocks, then one frame at a time with a two-phase handshake ----
    wire        f_empty;
    wire [143:0] f_dout;
    reg         f_rd = 1'b0;
    async_fifo #(.WIDTH(144), .AW(6)) u_fifo (
        .wclk(eclk), .wr_en(frame_valid), .din({frame_from, frame}), .full(), .wr_count(),
        .rclk(clk50), .rd_en(f_rd), .dout(f_dout), .empty(f_empty), .rd_count()
    );
    (* ASYNC_REG = "TRUE" *) reg [7:0] c1 = 8'd0;   // key, psw, adb, taken, send, store
    (* ASYNC_REG = "TRUE" *) reg [7:0] c2 = 8'd0;
    wire key = (emio_o[63:48] == 16'hADB1);
    always @(posedge clk50) begin
        c1 <= {2'b00, key, emio_o[39], emio_o[38], emio_o[37], emio_o[36], emio_o[35]};
        c2 <= c1;
    end
    reg [47:0] head = 48'd0;
    reg [95:0] head_from = 96'd0;
    reg [11:0] gap = 12'd0;                         // clocks since the last frame was taken
    reg        head_tog = 1'b0;
    reg [1:0]  fst = 2'd0;
    always @(posedge clk50) begin
        f_rd <= 1'b0;
        if (c2[2] != head_tog) gap <= 12'd0;
        else if (gap != FRAME_GAP) gap <= gap + 12'd1;
        case (fst)
            2'd0: if (!f_empty && c2[2] == head_tog && gap == FRAME_GAP) begin f_rd <= 1'b1; fst <= 2'd1; end
            2'd1: fst <= 2'd2;                      // the FIFO sees f_rd
            2'd2: begin {head_from, head} <= f_dout; fst <= 2'd3; end
            default: begin head_tog <= ~head_tog; fst <= 2'd0; end      // the data has been there for a clock
        endcase
    end

    // ---- chip temperature and the overheating switch (designs/osrx_boot/src/temp_guard.c) ----
    (* ASYNC_REG = "TRUE" *) reg [3:0] h1 = 4'd0;
    (* ASYNC_REG = "TRUE" *) reg [3:0] h2 = 4'd0;
    reg [7:0] temp = 8'd0;
    reg       temp_bit = 1'b0;
    always @(posedge clk50) begin
        h1 <= emio_o[43:40];
        h2 <= h1;
        if (h2[3:1] == 3'd0) temp <= temp_c;
        temp_bit <= temp[h2[3:1]];
    end
    assign cool = c2[5] && h2[0];

    // ---- the answer: eight words, then the flip that sends them ----
    reg [255:0] ext = 256'd0;
    reg         store_d = 1'b0, send_d = 1'b0, send_p = 1'b0;
    always @(posedge clk50) begin
        store_d <= c2[0];
        send_d  <= c2[1];
        send_p  <= (c2[1] != send_d);
        if (c2[0] != store_d)
            ext[255 - 32 * emio_o[34:32] -: 32] <= emio_o[31:0];        // stable since before the flip
    end
    cdc_bundle #(.W(352)) u_reply (.src_clk(clk50), .tick(send_p), .din({head_from, ext}), .dst_clk(eclk),
                                   .dout({reply_to, reply_ext}), .updated(reply_req));

    // ---- lines in: two flops, then a level must hold for FILTER clocks ----
    (* ASYNC_REG = "TRUE" *) reg [1:0] l1 = 2'b11;
    (* ASYNC_REG = "TRUE" *) reg [1:0] l2 = 2'b11;
    reg [1:0] line = 2'b11;
    reg [7:0] n0 = 8'd0, n1 = 8'd0;
    always @(posedge clk50) begin
        l1 <= {psw_in, adb_in};
        l2 <= l1;
        if (l2[0] == line[0]) n0 <= 8'd0;
        else if (n0 == FILTER - 1) begin line[0] <= l2[0]; n0 <= 8'd0; end
        else n0 <= n0 + 8'd1;
        if (l2[1] == line[1]) n1 <= 8'd0;
        else if (n1 == FILTER - 1) begin line[1] <= l2[1]; n1 <= 8'd0; end
        else n1 <= n1 + 8'd1;
    end

    // ---- lines out, with the guard ----
    reg [14:0] adb_t = 15'd0;
    reg [28:0] psw_t = 29'd0;
    reg        cut = 1'b0;
    wire adb_want = c2[5] && c2[3];
    wire psw_want = c2[5] && c2[4];
    always @(posedge clk50) begin
        if (!adb_want) begin
            adb_t   <= 15'd0;
            adb_low <= 1'b0;
        end else if (adb_t == ADB_MAX) begin
            adb_low <= 1'b0;
            cut     <= 1'b1;
        end else begin
            adb_t   <= adb_t + 15'd1;
            adb_low <= 1'b1;
            cut     <= 1'b0;
        end
        if (!psw_want) begin
            psw_t   <= 29'd0;
            psw_low <= 1'b0;
        end else if (psw_t == PSW_MAX)
            psw_low <= 1'b0;
        else begin
            psw_t   <= psw_t + 29'd1;
            psw_low <= 1'b1;
        end
    end

    assign emio_i = {8'hA1, 1'b0, temp_bit, send_d, store_d, cut, line[1], line[0], head_tog, head[15:0], head[47:16]};
endmodule

`default_nettype wire
