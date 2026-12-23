// Gigabit Ethernet transmitter on GMII. Four sources, in this order of priority: ARP replies, status replies,
// data packets from a FIFO (used for video), and a test stream of UDP packets back to back at line rate.
//
// Status reply and test stream share one payload layout: "ACZS", a 32-bit packet number (FFFFFFFF in a status
// reply), the five 32-bit receive counters, 256 further status bits (ext, zero when unused), all sampled when the
// packet starts, then filler bytes that count up from the payload offset. A status reply has 64 payload bytes.
// No UDP checksum (allowed for IPv4).
//
// The test stream stops by itself STREAM_ALIVE clocks after the last stream_start or stream_keep pulse: when the
// host that asked for it goes away, the network is not flooded for the rest of the stream.
//
// Data packets: when vid_ready is high, one packet with the 8-byte header vid_hdr and vid_len bytes from the data
// source goes to vid_mac / vid_ip / vid_port. vid_hdr, vid_len and the address must have been stable for at least
// four clocks when vid_ready rises (the IP checksum is computed from them). vid_take pulses when the packet
// starts; vid_rd asks for the next data byte, which must appear on vid_data in the following clock. vid_len may be
// 1 to 1464; a packet shorter than the Ethernet minimum gets zero padding after its data (the IP and UDP lengths
// stay the true ones, so the receiver's stack removes the padding).
`timescale 1ns / 1ps
module eth_tx #(
    parameter [47:0] LOCAL_MAC  = 48'h02_AC_70_15_00_01,
    parameter [31:0] LOCAL_IP   = {8'd192, 8'd168, 8'd1, 8'd50},
    parameter [15:0] LOCAL_PORT = 16'd5000,
    parameter integer STREAM_ALIVE = 125_000_000
) (
    input  wire         clk,
    input  wire         rst,
    input  wire         arp_req,
    input  wire [47:0]  arp_mac,
    input  wire [31:0]  arp_ip,
    input  wire         stat_req,           // one status reply to stat_mac / stat_ip / stat_port
    input  wire [47:0]  stat_mac,
    input  wire [31:0]  stat_ip,
    input  wire [15:0]  stat_port,
    input  wire         stream_start,       // a new command replaces a running stream; count 0 stops it
    input  wire         stream_keep,        // the stream's host is still there
    input  wire [21:0]  stream_count,
    input  wire [10:0]  stream_size,        // payload bytes, 64..1472
    input  wire [47:0]  peer_mac,
    input  wire [31:0]  peer_ip,
    input  wire [15:0]  peer_port,
    input  wire [159:0] stats,
    input  wire [255:0] ext,
    input  wire         vid_ready,
    input  wire [47:0]  vid_mac,
    input  wire [31:0]  vid_ip,
    input  wire [15:0]  vid_port,
    input  wire [63:0]  vid_hdr,
    input  wire [10:0]  vid_len,
    input  wire [7:0]   vid_data,
    output wire         vid_rd,
    output reg          vid_take = 1'b0,
    output reg  [7:0]   txd = 8'd0,
    output reg          tx_en = 1'b0
);
    localparam [2:0] T_IDLE = 3'd0, T_PRE = 3'd1, T_HDR = 3'd2, T_PAY = 3'd3, T_FCS = 3'd4, T_IFG = 3'd5;
    localparam integer HDR_BYTES = 42, INFO_BYTES = 60;
    localparam [10:0]  STAT_SIZE = 11'd64;

    function [31:0] crc_next(input [31:0] c, input [7:0] d);
        integer i;
        reg [31:0] x;
        begin
            x = c ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1) x = x[0] ? (x >> 1) ^ 32'hEDB88320 : (x >> 1);
            crc_next = x;
        end
    endfunction

    // IP header checksum over the constant fields, the total length and the two addresses, in three clocks.
    // (version/IHL/TOS 4500, identification 0000, flags 4000, TTL 64 + protocol 17 = 4011)
    function [19:0] sum_fixed(input [15:0] total_len);
        sum_fixed = 20'h04500 + {4'd0, total_len} + 20'h04000 + 20'h04011;
    endfunction
    function [19:0] sum_addr(input [31:0] dst);
        sum_addr = {4'd0, LOCAL_IP[31:16]} + {4'd0, LOCAL_IP[15:0]} + {4'd0, dst[31:16]} + {4'd0, dst[15:0]};
    endfunction
    function [15:0] sum_fold(input [19:0] s);
        reg [16:0] f;
        begin
            f = {1'b0, s[15:0]} + {13'd0, s[19:16]};
            sum_fold = ~(f[15:0] + {15'd0, f[16]});
        end
    endfunction

    // ---- requests ----
    reg         arp_pending = 1'b0, stat_pending = 1'b0;
    reg [47:0]  a_mac = 48'd0, s_mac = 48'd0;
    reg [31:0]  a_ip = 32'd0, s_ip = 32'd0;
    reg [15:0]  s_port = 16'd0;
    reg [2:0]   s_prep = 3'd0;              // clocks until the status reply's checksum is ready
    reg [21:0]  left = 22'd0;
    reg [10:0]  size = 11'd64;
    reg [47:0]  p_mac = 48'd0;
    reg [31:0]  p_ip = 32'd0;
    reg [15:0]  p_port = 16'd0;
    reg [31:0]  seq = 32'd0;
    reg [2:0]   prep = 3'd0;                // clocks until the stream's checksum is ready
    reg [31:0]  alive = 32'd0;
    reg [19:0]  sum_a = 20'd0, sum_b = 20'd0, sum_c = 20'd0;
    reg [15:0]  ip_csum = 16'd0;
    reg [19:0]  vsum_a = 20'd0, vsum_b = 20'd0, vsum_c = 20'd0;
    reg [15:0]  vid_csum = 16'd0;
    reg [19:0]  ssum_b = 20'd0, ssum_c = 20'd0;
    reg [15:0]  stat_csum = 16'd0;

    wire [15:0] ip_len   = 16'd28 + {5'd0, size};
    wire [15:0] udp_len  = 16'd8 + {5'd0, size};
    wire [15:0] vip_len  = 16'd36 + {5'd0, vid_len};        // IP 20 + UDP 8 + data header 8 + data
    wire [15:0] vudp_len = 16'd16 + {5'd0, vid_len};
    wire [15:0] sip_len  = 16'd28 + {5'd0, STAT_SIZE};
    wire [15:0] sudp_len = 16'd8 + {5'd0, STAT_SIZE};

    // ---- frame generator ----
    reg [2:0]   st = T_IDLE;
    reg [335:0] hdr = 336'd0;
    reg [479:0] info = 480'd0;
    reg [63:0]  vhdr = 64'd0;
    reg [10:0]  cnt = 11'd0;
    reg [10:0]  pay_len = 11'd0;
    reg [10:0]  vlen = 11'd0;               // data bytes of the video packet being sent
    reg         is_arp = 1'b0, is_vid = 1'b0;
    reg [31:0]  crc = 32'hFFFFFFFF;
    wire [31:0] fcs = ~crc;
    wire [7:0]  pay_byte = is_arp ? 8'd0 :
                           is_vid ? ((cnt < 11'd8) ? vhdr[63:56] : (cnt < 11'd8 + vlen) ? vid_data : 8'd0) :
                           (cnt < INFO_BYTES) ? info[479:472] : cnt[7:0];

    // the byte for payload position 8 + n is asked for in the clock of position 7 + n
    assign vid_rd = (st == T_PAY) && is_vid && (cnt >= 11'd7) && (cnt < 11'd7 + vlen);

    always @(posedge clk) begin
        vid_take <= 1'b0;
        if (rst) begin
            arp_pending <= 1'b0;
            stat_pending <= 1'b0;
            left <= 22'd0;
            prep <= 3'd0;
            alive <= 32'd0;
            st <= T_IDLE;
            tx_en <= 1'b0;
        end else begin
            if (prep != 3'd0)   prep   <= prep - 3'd1;
            if (s_prep != 3'd0) s_prep <= s_prep - 3'd1;
            sum_a     <= sum_fixed(ip_len);
            sum_b     <= sum_addr(p_ip);
            sum_c     <= sum_a + sum_b;
            ip_csum   <= sum_fold(sum_c);
            vsum_a    <= sum_fixed(vip_len);
            vsum_b    <= sum_addr(vid_ip);
            vsum_c    <= vsum_a + vsum_b;
            vid_csum  <= sum_fold(vsum_c);
            ssum_b    <= sum_addr(s_ip);
            ssum_c    <= sum_fixed(sip_len) + ssum_b;
            stat_csum <= sum_fold(ssum_c);

            // the stream lives only while its host keeps talking
            if (stream_start || stream_keep) alive <= STREAM_ALIVE;
            else if (alive != 32'd0)         alive <= alive - 32'd1;

            // frames
            case (st)
                T_IDLE: begin
                    tx_en <= 1'b0;
                    cnt   <= 11'd0;
                    if (arp_pending) begin
                        arp_pending <= 1'b0;
                        is_arp  <= 1'b1;
                        is_vid  <= 1'b0;
                        pay_len <= 11'd18;
                        hdr <= {a_mac, LOCAL_MAC, 16'h0806,
                                16'h0001, 16'h0800, 8'd6, 8'd4, 16'h0002, LOCAL_MAC, LOCAL_IP, a_mac, a_ip};
                        st <= T_PRE;
                    end else if (stat_pending && s_prep == 3'd0 && !stat_req) begin
                        stat_pending <= 1'b0;
                        is_arp  <= 1'b0;
                        is_vid  <= 1'b0;
                        pay_len <= STAT_SIZE;
                        hdr <= {s_mac, LOCAL_MAC, 16'h0800,
                                16'h4500, sip_len, 16'h0000, 16'h4000, 16'h4011, stat_csum, LOCAL_IP, s_ip,
                                LOCAL_PORT, s_port, sudp_len, 16'h0000};
                        info <= {32'h41_43_5A_53, 32'hFFFFFFFF, stats, ext};
                        st <= T_PRE;
                    end else if (vid_ready && !vid_take) begin
                        is_arp   <= 1'b0;
                        is_vid   <= 1'b1;
                        vid_take <= 1'b1;
                        vlen     <= vid_len;
                        pay_len  <= (vid_len < 11'd10) ? 11'd18 : 11'd8 + vid_len;
                        hdr <= {vid_mac, LOCAL_MAC, 16'h0800,
                                16'h4500, vip_len, 16'h0000, 16'h4000, 16'h4011, vid_csum, LOCAL_IP, vid_ip,
                                LOCAL_PORT, vid_port, vudp_len, 16'h0000};
                        vhdr <= vid_hdr;
                        st <= T_PRE;
                    end else if (left != 22'd0 && prep == 3'd0 && !stream_start) begin
                        is_arp  <= 1'b0;
                        is_vid  <= 1'b0;
                        pay_len <= size;
                        hdr <= {p_mac, LOCAL_MAC, 16'h0800,
                                16'h4500, ip_len, 16'h0000, 16'h4000, 16'h4011, ip_csum, LOCAL_IP, p_ip,
                                LOCAL_PORT, p_port, udp_len, 16'h0000};
                        info <= {32'h41_43_5A_53, seq, stats, ext};               // "ACZS"
                        left <= left - 22'd1;       // counted when the packet starts: a packet in flight when
                        seq  <= seq + 32'd1;        // a new stream command arrives belongs to the old stream
                        st <= T_PRE;
                    end
                end
                T_PRE: begin
                    tx_en <= 1'b1;
                    txd   <= (cnt == 11'd7) ? 8'hD5 : 8'h55;
                    crc   <= 32'hFFFFFFFF;
                    if (cnt == 11'd7) begin cnt <= 11'd0; st <= T_HDR; end
                    else cnt <= cnt + 11'd1;
                end
                T_HDR: begin
                    txd <= hdr[335:328];
                    crc <= crc_next(crc, hdr[335:328]);
                    hdr <= {hdr[327:0], 8'd0};
                    if (cnt == HDR_BYTES - 1) begin cnt <= 11'd0; st <= T_PAY; end
                    else cnt <= cnt + 11'd1;
                end
                T_PAY: begin
                    txd  <= pay_byte;
                    crc  <= crc_next(crc, pay_byte);
                    info <= {info[471:0], 8'd0};
                    vhdr <= {vhdr[55:0], 8'd0};
                    if (cnt == pay_len - 11'd1) begin cnt <= 11'd0; st <= T_FCS; end
                    else cnt <= cnt + 11'd1;
                end
                T_FCS: begin
                    case (cnt[1:0])
                        2'd0: txd <= fcs[7:0];
                        2'd1: txd <= fcs[15:8];
                        2'd2: txd <= fcs[23:16];
                        default: txd <= fcs[31:24];
                    endcase
                    if (cnt == 11'd3) begin cnt <= 11'd0; st <= T_IFG; end
                    else cnt <= cnt + 11'd1;
                end
                T_IFG: begin                 // 11 idle byte times here + 1 in T_IDLE = the 12 required between frames
                    tx_en <= 1'b0;
                    txd   <= 8'd0;
                    if (cnt == 11'd10) st <= T_IDLE;
                    cnt <= cnt + 11'd1;
                end
                default: st <= T_IDLE;
            endcase

            // Requests come after the frame generator on purpose: a request that arrives in the very clock in
            // which the previous one is taken must stay pending.
            if (arp_req) begin
                arp_pending <= 1'b1;
                a_mac <= arp_mac;
                a_ip  <= arp_ip;
            end
            if (stat_req) begin
                stat_pending <= 1'b1;
                s_mac  <= stat_mac;
                s_ip   <= stat_ip;
                s_port <= stat_port;
                s_prep <= 3'd5;
            end
            if (stream_start) begin
                left   <= stream_count;
                size   <= stream_size;
                p_mac  <= peer_mac;
                p_ip   <= peer_ip;
                p_port <= peer_port;
                seq    <= 32'd0;
                prep   <= 3'd5;
            end else if (alive == 32'd0) begin
                left <= 22'd0;
            end
        end
    end
endmodule
