// Decoded HDMI video to gigabit Ethernet on the PL port, (same receiver and
// transmitter, eth_rx.v / eth_tx.v of designs/eth_udp, and the same dual-clock FIFO).
//
// UDP commands to LOCAL_IP : LOCAL_PORT (payload "ACZ1", command byte, 32-bit argument, 16-bit size; commands 1
// to 4 of eth_rx.v work here too):
//   5  video on    send one frame in every <argument bits 3:0> frames (0 or 1: every frame) to the sender of this
//                  command for the next KEEPALIVE clocks (about two seconds); repeat it to keep the video running
//   6  video off
//  16  aux         {argument, size} goes out on aux_valid / aux_frame, with the sender's address on aux_from, for
//                  logic outside this module (adb_bridge.v); aux_reply sends one packet laid out like a status
//                  packet, with aux_ext in bytes 28..59, to the address on aux_to
// Status (bytes 28..59 of every status packet, big-endian):
//   28-29 active pixels per line        30-31 active lines per frame     32-33 pixel clocks per line
//   34-37 pixel clocks per frame        38-39 frames received            40-41 segments dropped (FIFO full)
//   42-44 125 MHz clocks per 65536 pixel clocks (0xFFFFFF: no pixel clock)
//   45    bit0 video on, bits 3..1 lanes aligned (lane 0 = bit 1), bit 4 receiver MMCM locked
//   46    frame divider                 47    realigns by vid_watch.v (0 in designs without it)
//   48-51 video packets sent            52-53 / 54-55 / 56-57 invalid words on lane 0 / 1 / 2 (saturating)
//   58-59 IDELAY taps {1'b0, lane 2, lane 1, lane 0} (5 bits each)
// Video packet (UDP payload): 8-byte header = frame number, 8'h48 ("H"), line[15:0], byte offset in the line[15:0],
// length[15:0]; then that many bytes: RGB565 pixels, low byte first.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module hdmi_eth #(
    parameter [47:0] LOCAL_MAC  = 48'h02_AC_70_15_00_01,
    parameter [31:0] LOCAL_IP   = {8'd192, 8'd168, 8'd1, 8'd50},
    parameter [15:0] LOCAL_PORT = 16'd5000,
    parameter [31:0] NETMASK    = 32'hFF_FF_FF_00,
    parameter integer SEG_PX    = 648,
    parameter integer DATA_AW   = 12,
    parameter integer KEEPALIVE = 250_000_000,
    parameter integer FRAME_GAP = 2048              // see vid_capture.v
) (
    input  wire        clk,                         // 125 MHz Ethernet clock
    input  wire        rst,
    input  wire [7:0]  gmii_rxd,
    input  wire        gmii_rx_dv,
    output wire [7:0]  gmii_txd,
    output wire        gmii_tx_en,
    output wire        frame_ok,
    output wire        video_on,
    // receiver, on its pixel clock
    input  wire        pclk,
    input  wire        ce,                          // a new pixel (1 with the MMCM receiver)
    input  wire        de,
    input  wire [7:0]  red,
    input  wire [7:0]  green,
    input  wire [7:0]  blue,
    input  wire        rx_locked,                   // asynchronous
    input  wire [2:0]  aligned,
    input  wire [95:0] lane_errors,
    input  wire [14:0] eye_tap,
    input  wire        frame_tick,                  // from vid_measure: the values below are new
    input  wire [15:0] h_period,
    input  wire [15:0] h_active,
    input  wire [15:0] v_active,
    input  wire [31:0] frame_clocks,
    input  wire [15:0] frames,
    input  wire [7:0]  realigns,                    // on pclk
    // command 16 and its answer, on clk (tie aux_reply and aux_ext to 0 when unused)
    output reg         aux_valid = 1'b0,
    output reg  [47:0] aux_frame = 48'd0,
    output reg  [95:0] aux_from = 96'd0,            // {MAC, IP, port}
    input  wire        aux_reply,                   // one clock; aux_ext and aux_to must then stay for 2 x HOLD
    input  wire [255:0] aux_ext,
    input  wire [95:0] aux_to
);
    // ------------------------------------------------------------------ Ethernet receive
    wire        arp_req, cmd_stream, cmd_status, cmd_valid;
    wire [47:0] arp_mac, peer_mac, cmd_mac;
    wire [31:0] arp_ip, peer_ip, cmd_ip, cmd_arg;
    wire [15:0] peer_port, cmd_port, cmd_len;
    wire [7:0]  cmd_code;
    wire [21:0] cmd_count;
    wire [10:0] cmd_size;
    wire [31:0] n_good, n_bad, n_udp, n_udp_bytes, n_seq_err;
    eth_rx #(.LOCAL_MAC(LOCAL_MAC), .LOCAL_IP(LOCAL_IP), .LOCAL_PORT(LOCAL_PORT), .NETMASK(NETMASK)) u_rx (
        .clk(clk), .rst(rst), .rxd(gmii_rxd), .rx_dv(gmii_rx_dv),
        .arp_req(arp_req), .arp_mac(arp_mac), .arp_ip(arp_ip),
        .cmd_stream(cmd_stream), .cmd_status(cmd_status), .cmd_count(cmd_count), .cmd_size(cmd_size),
        .peer_mac(peer_mac), .peer_ip(peer_ip), .peer_port(peer_port),
        .cmd_valid(cmd_valid), .cmd_code(cmd_code), .cmd_arg(cmd_arg), .cmd_len(cmd_len),
        .cmd_mac(cmd_mac), .cmd_ip(cmd_ip), .cmd_port(cmd_port),
        .n_good(n_good), .n_bad(n_bad), .n_udp(n_udp), .n_udp_bytes(n_udp_bytes), .n_seq_err(n_seq_err),
        .frame_ok(frame_ok)
    );

    // ------------------------------------------------------------------ commands 5 and 6
    reg [31:0] alive = 32'd0;
    reg [47:0] vid_mac = 48'd0;
    reg [31:0] vid_ip = 32'd0;
    reg [15:0] vid_port = 16'd0;
    reg [3:0]  divider = 4'd1;
    reg        video_on_r = 1'b0;                   // registered: it crosses into the pixel clock domain
    assign video_on = video_on_r;
    always @(posedge clk) begin
        video_on_r <= (alive != 32'd0);
        if (rst)
            alive <= 32'd0;
        else begin
            if (alive != 32'd0) alive <= alive - 32'd1;
            if (cmd_valid) begin
                case (cmd_code)
                    8'd5: begin
                        alive <= KEEPALIVE;
                        vid_mac <= cmd_mac;
                        vid_ip <= cmd_ip;
                        vid_port <= cmd_port;
                        divider <= cmd_arg[3:0];
                    end
                    8'd6: alive <= 32'd0;
                    default: ;
                endcase
            end
        end
    end

    // ------------------------------------------------------------------ command 16
    // eth_tx samples the status bits when the packet starts, so a request keeps its source selected for HOLD
    // clocks: longer than the longest packet (1522 + 20 bytes) and an ARP reply that may go first.
    localparam [11:0] HOLD = 12'd2500;              // 20 us
    reg [47:0] hs_mac = 48'd0;
    reg [31:0] hs_ip = 32'd0;
    reg [15:0] hs_port = 16'd0;
    reg        aux_pend = 1'b0, hs_pend = 1'b0, sel_aux = 1'b0, stat_req = 1'b0;
    reg [11:0] hold = 12'd0;
    always @(posedge clk) begin
        aux_valid <= 1'b0;
        stat_req  <= 1'b0;
        if (rst) begin
            aux_pend <= 1'b0;
            hs_pend  <= 1'b0;
            hold     <= 12'd0;
        end else begin
            if (hold != 12'd0) hold <= hold - 12'd1;
            else if (aux_pend) begin
                aux_pend <= 1'b0; sel_aux <= 1'b1; stat_req <= 1'b1; hold <= HOLD;
            end else if (hs_pend) begin
                hs_pend <= 1'b0; sel_aux <= 1'b0; stat_req <= 1'b1; hold <= HOLD;
            end
            if (aux_reply) aux_pend <= 1'b1;        // after the arbiter: a new request must stay pending
            if (cmd_status) begin
                hs_pend <= 1'b1;
                hs_mac  <= cmd_mac;
                hs_ip   <= cmd_ip;
                hs_port <= cmd_port;
            end
            if (cmd_valid && cmd_code == 8'd16) begin
                aux_valid <= 1'b1;
                aux_frame <= {cmd_arg, cmd_len};
                aux_from  <= {cmd_mac, cmd_ip, cmd_port};
            end
        end
    end

    // ------------------------------------------------------------------ pixel side and FIFOs
    wire               d_wr, s_wr, s_empty;
    wire [5:0]         s_wcount;
    wire [15:0]        d_din, d_dout;
    wire [42:0]        s_din, s_dout;
    wire [DATA_AW:0]   d_wcount, d_rcount;
    wire [15:0]        drops;
    reg                s_rd = 1'b0;
    wire               d_rd;
    vid_capture #(.SEG_PX(SEG_PX), .DATA_AW(DATA_AW), .FRAME_GAP(FRAME_GAP)) u_cap (
        .pclk(pclk), .ce(ce), .de(de), .red(red), .green(green), .blue(blue), .enable(video_on_r), .divider(divider),
        .d_wr(d_wr), .d_din(d_din), .d_count(d_wcount),
        // "full" two entries early: the descriptor written in the previous clock is not counted yet
        .s_wr(s_wr), .s_din(s_din), .s_full(s_wcount >= 6'd30), .drops(drops)
    );
    async_fifo #(.WIDTH(16), .AW(DATA_AW)) u_data (
        .wclk(pclk), .wr_en(d_wr), .din(d_din), .full(), .wr_count(d_wcount),
        .rclk(clk), .rd_en(d_rd), .dout(d_dout), .empty(), .rd_count(d_rcount)
    );
    async_fifo #(.WIDTH(43), .AW(5)) u_desc (
        .wclk(pclk), .wr_en(s_wr), .din(s_din), .full(), .wr_count(s_wcount),
        .rclk(clk), .rd_en(s_rd), .dout(s_dout), .empty(s_empty), .rd_count()
    );

    // ------------------------------------------------------------------ one descriptor at a time to the transmitter
    localparam [1:0] V_IDLE = 2'd0, V_LOAD = 2'd1, V_WAIT = 2'd2, V_READY = 2'd3;
    reg [1:0]   vst = V_IDLE;
    reg [2:0]   settle = 3'd0;
    reg [31:0]  n_video = 32'd0;
    wire        vid_take, vid_rd;
    wire [7:0]  v_frame = s_dout[42:35];
    wire [11:0] v_line  = s_dout[34:23];
    wire [11:0] v_off   = s_dout[22:11];
    wire [10:0] v_len   = s_dout[10:0];
    wire        vid_ready = (vst == V_READY);
    always @(posedge clk) begin
        s_rd <= 1'b0;
        case (vst)
            V_IDLE:  if (!s_empty) begin s_rd <= 1'b1; vst <= V_LOAD; end
            V_LOAD:  begin settle <= 3'd5; vst <= V_WAIT; end
            V_WAIT:  begin
                if (settle != 3'd0) settle <= settle - 3'd1;
                else if (d_rcount >= v_len[10:1]) vst <= V_READY;     // words, two bytes each
            end
            default: if (vid_take) begin n_video <= n_video + 32'd1; vst <= V_IDLE; end
        endcase
    end
    // 16-bit words to bytes: the transmitter asks for one byte per vid_rd and takes it in the next clock. Every
    // packet has an even length, so a packet always starts with the low byte of a word.
    reg phase = 1'b0, hi = 1'b0;
    always @(posedge clk) begin
        if (vid_take)
            phase <= 1'b0;
        else if (vid_rd)
            phase <= ~phase;
        if (vid_rd)
            hi <= phase;
    end
    assign d_rd = vid_rd && !phase && !vid_take;
    wire [7:0] vid_data = hi ? d_dout[15:8] : d_dout[7:0];

    // ------------------------------------------------------------------ pixel clock frequency, measured here
    reg [15:0] pdiv = 16'd0;
    always @(posedge pclk) if (ce) pdiv <= pdiv + 16'd1;    // counts pixels
    (* ASYNC_REG = "TRUE" *) reg pd1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg pd2 = 1'b0;
    reg        pd3 = 1'b0;
    reg [23:0] pclk_run = 24'd0, pclk_meas = 24'hFFFFFF;
    always @(posedge clk) begin
        pd1 <= pdiv[15];
        pd2 <= pd1;
        pd3 <= pd2;
        if (pd2 && !pd3) begin
            pclk_meas <= pclk_run;
            pclk_run  <= 24'd1;
        end else if (pclk_run != 24'hFFFFFF)
            pclk_run <= pclk_run + 24'd1;
        else
            pclk_meas <= 24'hFFFFFF;
    end

    // ------------------------------------------------------------------ receiver status to this clock
    function [15:0] sat16(input [31:0] x);
        sat16 = (x > 32'hFFFF) ? 16'hFFFF : x[15:0];
    endfunction
    reg [19:0] slow = 20'd0;
    always @(posedge pclk) slow <= slow + 20'd1;
    localparam integer WS = 16 * 3 + 32 + 16 + 3 + 16 * 3 + 15 + 16 + 8;
    wire [WS-1:0] st_p = {h_active, v_active, h_period, frame_clocks, frames, aligned,
                          sat16(lane_errors[31:0]), sat16(lane_errors[63:32]), sat16(lane_errors[95:64]), eye_tap,
                          drops, realigns};
    wire [WS-1:0] st;
    cdc_bundle #(.W(WS)) u_cdc (.src_clk(pclk), .tick(frame_tick || slow == 20'd0), .din(st_p), .dst_clk(clk),
                                .dout(st), .updated());
    (* ASYNC_REG = "TRUE" *) reg lk1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg lk2 = 1'b0;
    always @(posedge clk) begin
        lk1 <= rx_locked;
        lk2 <= lk1;
    end
    wire [15:0] s_h_active = st[WS-1 -: 16], s_v_active = st[WS-17 -: 16], s_h_period = st[WS-33 -: 16];
    wire [31:0] s_frame_clocks = st[WS-49 -: 32];
    wire [15:0] s_frames = st[WS-81 -: 16];
    wire [2:0]  s_aligned = st[WS-97 -: 3];
    wire [15:0] s_err0 = st[WS-100 -: 16], s_err1 = st[WS-116 -: 16], s_err2 = st[WS-132 -: 16];
    wire [14:0] s_taps = st[WS-148 -: 15];
    wire [15:0] s_drops = st[23:8];
    wire [7:0]  s_realigns = st[7:0];
    wire [255:0] ext = {
        s_h_active, s_v_active, s_h_period, s_frame_clocks, s_frames, s_drops, pclk_meas,
        3'd0, lk2, s_aligned, video_on_r, 4'd0, divider, s_realigns,
        n_video, s_err0, s_err1, s_err2, 1'b0, s_taps
    };

    // ------------------------------------------------------------------ Ethernet transmit
    eth_tx #(.LOCAL_MAC(LOCAL_MAC), .LOCAL_IP(LOCAL_IP), .LOCAL_PORT(LOCAL_PORT)) u_tx (
        .clk(clk), .rst(rst),
        .arp_req(arp_req), .arp_mac(arp_mac), .arp_ip(arp_ip),
        .stat_req(stat_req), .stat_mac(sel_aux ? aux_to[95:48] : hs_mac),
        .stat_ip(sel_aux ? aux_to[47:16] : hs_ip), .stat_port(sel_aux ? aux_to[15:0] : hs_port),
        .stream_start(cmd_stream), .stream_keep(cmd_valid && cmd_ip == peer_ip),
        .stream_count(cmd_count), .stream_size(cmd_size),
        .peer_mac(peer_mac), .peer_ip(peer_ip), .peer_port(peer_port),
        .stats({n_good, n_bad, n_udp, n_udp_bytes, n_seq_err}), .ext(sel_aux ? aux_ext : ext),
        .vid_ready(vid_ready), .vid_mac(vid_mac), .vid_ip(vid_ip), .vid_port(vid_port),
        .vid_hdr({v_frame, 8'h48, 4'd0, v_line, 4'd0, v_off, 5'd0, v_len}), .vid_len(v_len),
        .vid_data(vid_data), .vid_rd(vid_rd), .vid_take(vid_take),
        .txd(gmii_txd), .tx_en(gmii_tx_en)
    );
endmodule

`default_nettype wire
