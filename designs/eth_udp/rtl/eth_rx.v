// Gigabit Ethernet receiver on GMII (8 bits per clock at 125 MHz): checks the frame CRC, answers the questions
// "is this an ARP request for us" and "is this a UDP command for us", and keeps counters.
//
// UDP commands (to LOCAL_IP : LOCAL_PORT), payload = "ACZ1", command byte, 32-bit argument, 16-bit size:
//   1  stream   send <argument> (up to 4194303) UDP packets with <size> payload bytes back to the sender.
//               The stream ends by itself about a second after the sender's last command of any kind, so a
//               host that wants a long stream keeps sending something (code 9 does nothing else).
//   2  data     counted only; <argument> is a sequence number, gaps are counted in n_seq_err
//   3  status   send one packet with the counters to the sender (a running stream is not disturbed)
//   4  clear    zero the counters and the expected sequence number
// Commands are accepted only from a unicast MAC address and an IP address in our subnet (NETMASK), unfragmented.
// Every command, these four and any other code, is also handed out on cmd_valid / cmd_code / cmd_arg / cmd_len
// with the sender's address, for logic outside this module (hdmi_eth uses some).
// Every valid UDP packet to our port counts in n_udp / n_udp_bytes, whatever its payload.
`timescale 1ns / 1ps
module eth_rx #(
    parameter [47:0] LOCAL_MAC  = 48'h02_AC_70_15_00_01,
    parameter [31:0] LOCAL_IP   = {8'd192, 8'd168, 8'd1, 8'd50},
    parameter [15:0] LOCAL_PORT = 16'd5000,
    parameter [31:0] NETMASK    = 32'hFF_FF_FF_00
) (
    input  wire        clk,
    input  wire        rst,
    input  wire [7:0]  rxd,
    input  wire        rx_dv,
    // ARP request for our address: answer to arp_mac / arp_ip
    output reg         arp_req = 1'b0,
    output reg  [47:0] arp_mac = 48'd0,
    output reg  [31:0] arp_ip = 32'd0,
    // stream command: send cmd_count packets of cmd_size payload bytes to the peer
    output reg         cmd_stream = 1'b0,
    output reg         cmd_status = 1'b0,   // status request: answer once to cmd_mac / cmd_ip / cmd_port
    output reg  [21:0] cmd_count = 22'd0,
    output reg  [10:0] cmd_size = 11'd0,
    output reg  [47:0] peer_mac = 48'd0,
    output reg  [31:0] peer_ip = 32'd0,
    output reg  [15:0] peer_port = 16'd0,
    // any command, with its sender
    output reg         cmd_valid = 1'b0,
    output reg  [7:0]  cmd_code = 8'd0,
    output reg  [31:0] cmd_arg = 32'd0,
    output reg  [15:0] cmd_len = 16'd0,
    output reg  [47:0] cmd_mac = 48'd0,
    output reg  [31:0] cmd_ip = 32'd0,
    output reg  [15:0] cmd_port = 16'd0,
    // counters
    output reg  [31:0] n_good = 32'd0,      // frames with a correct CRC (any destination)
    output reg  [31:0] n_bad = 32'd0,       // frames with a wrong CRC or shorter than 64 bytes
    output reg  [31:0] n_udp = 32'd0,       // UDP packets to our address and port
    output reg  [31:0] n_udp_bytes = 32'd0, // their payload bytes
    output reg  [31:0] n_seq_err = 32'd0,   // data packets whose sequence number was not the expected one
    output reg         frame_ok = 1'b0      // one clock for every good frame
);
    localparam [1:0] S_IDLE = 2'd0, S_PRE = 2'd1, S_DATA = 2'd2, S_DROP = 2'd3;
    localparam integer HDR = 54;            // bytes kept: Ethernet 14 + IPv4 20 + UDP 8 + command 11, rounded up

    function [31:0] crc_next(input [31:0] c, input [7:0] d);
        integer i;
        reg [31:0] x;
        begin
            x = c ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1) x = x[0] ? (x >> 1) ^ 32'hEDB88320 : (x >> 1);
            crc_next = x;
        end
    endfunction

    reg [1:0]  st = S_IDLE;
    reg [11:0] idx = 12'd0;
    reg [31:0] crc = 32'hFFFFFFFF;
    reg [7:0]  hdr [0:HDR-1];
    reg        eof = 1'b0;

    always @(posedge clk) begin
        eof <= 1'b0;
        if (rst) begin
            st <= S_IDLE;
        end else begin
            case (st)
                // Preamble: anything up to 16 bytes, ended by the start-of-frame delimiter D5. The first byte can
                // be cut short on RGMII, so the preamble bytes themselves are not checked.
                S_IDLE: if (rx_dv) begin
                    idx <= 12'd0;
                    crc <= 32'hFFFFFFFF;
                    st  <= (rxd == 8'hD5) ? S_DATA : S_PRE;
                end
                S_PRE: begin
                    idx <= idx + 12'd1;
                    if (!rx_dv)             st <= S_IDLE;
                    else if (rxd == 8'hD5)  begin st <= S_DATA; idx <= 12'd0; end
                    else if (idx == 12'd16) st <= S_DROP;
                end
                S_DATA: begin
                    if (rx_dv) begin
                        crc <= crc_next(crc, rxd);
                        if (idx < HDR) hdr[idx] <= rxd;
                        if (idx != 12'hFFF) idx <= idx + 12'd1;
                    end else begin
                        eof <= 1'b1;
                        st  <= S_IDLE;
                    end
                end
                default: if (!rx_dv) st <= S_IDLE;
            endcase
        end
    end

    // ---- decode, one clock after the end of the frame ----
    wire [47:0] dmac  = {hdr[0], hdr[1], hdr[2], hdr[3], hdr[4], hdr[5]};
    wire [47:0] smac  = {hdr[6], hdr[7], hdr[8], hdr[9], hdr[10], hdr[11]};
    wire [15:0] etype = {hdr[12], hdr[13]};
    wire        to_us = (dmac == LOCAL_MAC);
    wire        bcast = (dmac == 48'hFFFFFFFFFFFF);

    // The CRC of a frame including its FCS leaves this constant in the register.
    wire good = (crc == 32'hDEBB20E3) && (idx >= 12'd64) && (idx != 12'hFFF);

    reg        d_valid = 1'b0, d_good = 1'b0, d_arp = 1'b0, d_udp = 1'b0, d_magic = 1'b0;
    always @(posedge clk) begin
        d_valid <= eof;
        d_good  <= good;
        // Whoever we answer must be one station on our own network: no group address as the sender (the answer
        // would go to everybody), no sender outside the subnet, no fragments.
        d_arp   <= (to_us || bcast) && (etype == 16'h0806) && ({hdr[20], hdr[21]} == 16'h0001) &&
                   ({hdr[38], hdr[39], hdr[40], hdr[41]} == LOCAL_IP) && !hdr[22][0];
        d_udp   <= to_us && (etype == 16'h0800) && (hdr[14] == 8'h45) && (hdr[23] == 8'h11) &&
                   ({hdr[30], hdr[31], hdr[32], hdr[33]} == LOCAL_IP) && ({hdr[36], hdr[37]} == LOCAL_PORT) &&
                   !hdr[6][0] && ((({hdr[26], hdr[27], hdr[28], hdr[29]} ^ LOCAL_IP) & NETMASK) == 32'd0) &&
                   (({hdr[20], hdr[21]} & 16'h3FFF) == 16'd0);
        // a command is 11 bytes: a shorter UDP payload would make us read frame padding as its arguments
        d_magic <= ({hdr[42], hdr[43], hdr[44], hdr[45]} == 32'h41_43_5A_31) &&   // "ACZ1"
                   ({hdr[38], hdr[39]} >= 16'd19);
    end

    wire [7:0]  cmd     = hdr[46];
    wire [31:0] arg     = {hdr[47], hdr[48], hdr[49], hdr[50]};
    wire [15:0] size    = {hdr[51], hdr[52]};
    wire [15:0] udp_len = {hdr[38], hdr[39]};
    reg  [31:0] seq_expected = 32'd0;

    always @(posedge clk) begin
        arp_req    <= 1'b0;
        cmd_stream <= 1'b0;
        cmd_status <= 1'b0;
        cmd_valid  <= 1'b0;
        frame_ok   <= 1'b0;
        if (rst) begin
            n_good <= 32'd0; n_bad <= 32'd0; n_udp <= 32'd0; n_udp_bytes <= 32'd0; n_seq_err <= 32'd0;
            seq_expected <= 32'd0;
        end else if (d_valid) begin
            if (!d_good) begin
                n_bad <= n_bad + 32'd1;
            end else begin
                n_good   <= n_good + 32'd1;
                frame_ok <= 1'b1;
                if (d_arp) begin
                    arp_req <= 1'b1;
                    arp_mac <= {hdr[22], hdr[23], hdr[24], hdr[25], hdr[26], hdr[27]};
                    arp_ip  <= {hdr[28], hdr[29], hdr[30], hdr[31]};
                end
                if (d_udp) begin
                    n_udp       <= n_udp + 32'd1;
                    n_udp_bytes <= n_udp_bytes + {16'd0, udp_len} - 32'd8;
                    if (d_magic) begin
                        cmd_valid <= 1'b1;
                        cmd_code  <= cmd;
                        cmd_arg   <= arg;
                        cmd_len   <= size;
                        cmd_mac   <= smac;
                        cmd_ip    <= {hdr[26], hdr[27], hdr[28], hdr[29]};
                        cmd_port  <= {hdr[34], hdr[35]};
                    end
                    if (d_magic && cmd == 8'd3) cmd_status <= 1'b1;
                    // a count that does not fit is refused, not cut down to something else
                    if (d_magic && cmd == 8'd1 && arg[31:22] == 10'd0) begin
                        cmd_stream <= 1'b1;
                        peer_mac   <= smac;
                        peer_ip    <= {hdr[26], hdr[27], hdr[28], hdr[29]};
                        peer_port  <= {hdr[34], hdr[35]};
                        cmd_count  <= arg[21:0];
                        cmd_size   <= (size < 16'd64) ? 11'd64 : (size > 16'd1472) ? 11'd1472 : size[10:0];
                    end
                    if (d_magic && cmd == 8'd2) begin
                        if (arg != seq_expected) n_seq_err <= n_seq_err + 32'd1;
                        seq_expected <= arg + 32'd1;
                    end
                    if (d_magic && cmd == 8'd4) begin
                        n_good <= 32'd0; n_bad <= 32'd0; n_udp <= 32'd0; n_udp_bytes <= 32'd0; n_seq_err <= 32'd0;
                        seq_expected <= 32'd0;
                    end
                end
            end
        end
    end
endmodule
