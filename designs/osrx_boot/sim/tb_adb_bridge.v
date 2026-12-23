// Self-checking testbench of the way from the PC to the PS program and back: hdmi_eth (with the real eth_rx /
// eth_tx) and adb_bridge, a host on GMII and a model of the program on the EMIO GPIOs.
// Checked: 40 frames sent back to back arrive in order, each once; the answer's 32 bytes, its FCS, IP checksum and
// addresses (every requester has its own MAC, IP and port); two frames of different senders that wait together get
// each their own answer; also when an HDMI status request comes at the same moment and while a full-size test stream runs (each request
// gets its own content); nothing is pulled without the key; the ADB guard lets go after ADB_MAX and works again;
// the PSW guard; glitches shorter than the filter are ignored; frames are taken without the Ethernet clock.
// Also vid_watch (short window): silent without a stable clock, asks again and again while
// the frames are small, uneven or missing, once more after the picture has come (back), a few times while an eye is narrow,
// and is silent then, also when the clock flickers.
// The chip temperature through the spare GPIOs, and the switch that turns the receiver off.
// Not covered: the PS7 cell and the pins, the program itself (mac_adb/test/test_zynq.c).
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
module tb_adb_bridge;
    localparam [47:0] MAC = 48'h02_AC_70_15_00_01;
    localparam [31:0] IP  = {8'd192, 8'd168, 8'd1, 8'd50}, NET = {8'd192, 8'd168, 8'd1, 8'd0};
    localparam [15:0] PORT = 16'd5000;
    reg         eclk = 1'b0, clk50 = 1'b0, rst = 1'b1, eth_run = 1'b1;
    reg  [7:0]  rxd = 8'd0;
    reg         rx_dv = 1'b0;
    wire [7:0]  txd;
    wire        tx_en;
    integer     errors = 0;
    always #4 if (eth_run) eclk = ~eclk;
    always #10 clk50 = ~clk50;

    wire         aux_valid, aux_reply;
    wire [47:0]  aux_frame;
    wire [255:0] aux_ext;
    wire [95:0]  aux_from, aux_to;
    // every requester is a machine of its own, told by its port: low byte p -> MAC 02:11:22:33:p:5A, IP .(p + 10)
    function [47:0] mac_of(input [15:0] port); mac_of = {32'h02_11_22_33, port[7:0], 8'h5A}; endfunction
    function [31:0] ip_of(input [15:0] port);  ip_of = NET + 32'd10 + port[4:0]; endfunction
    wire [63:0]  emio_i;
    reg  [63:0]  emio_o = 64'd0;
    reg          adb_ext = 1'b1, psw_ext = 1'b1;
    wire         adb_low, psw_low, cool;
    reg  [7:0]   temp_c = 8'd0, temp_got;
    integer      tb;
    hdmi_eth u_eth (
        .clk(eclk), .rst(rst), .gmii_rxd(rxd), .gmii_rx_dv(rx_dv), .gmii_txd(txd), .gmii_tx_en(tx_en),
        .frame_ok(), .video_on(), .pclk(clk50), .ce(1'b1), .de(1'b0), .red(8'd0), .green(8'd0), .blue(8'd0),
        .rx_locked(1'b1), .aligned(3'b101), .lane_errors(96'd0), .eye_tap(15'd0), .frame_tick(1'b0),
        .h_period(16'd1040), .h_active(16'd800), .v_active(16'd600), .frame_clocks(32'd693680), .frames(16'd7), .realigns(8'd0),
        .aux_valid(aux_valid), .aux_frame(aux_frame), .aux_from(aux_from), .aux_reply(aux_reply), .aux_ext(aux_ext),
        .aux_to(aux_to)
    );
    adb_bridge #(.ADB_MAX(2000), .PSW_MAX(5000)) dut (
        .eclk(eclk), .frame_valid(aux_valid), .frame(aux_frame), .frame_from(aux_from),
        .reply_req(aux_reply), .reply_ext(aux_ext), .reply_to(aux_to),
        .clk50(clk50), .emio_i(emio_i), .emio_o(emio_o), .temp_c(temp_c), .cool(cool),
        .adb_in(adb_ext && !adb_low), .adb_low(adb_low), .psw_in(psw_ext && !psw_low), .psw_low(psw_low)
    );

    task fail(input [511:0] what, input integer got, input integer want);
        begin
            errors = errors + 1;
            if (errors <= 30) $display("MISMATCH %0s: got %0d (0x%0h), want %0d (0x%0h)", what, got, got, want, want);
        end
    endtask
    function [31:0] crc_next(input [31:0] c, input [7:0] d);
        integer i;
        reg [31:0] v;
        begin
            v = c ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1) v = v[0] ? (v >> 1) ^ 32'hEDB88320 : (v >> 1);
            crc_next = v;
        end
    endfunction

    // ---- the PC ----
    reg [7:0] f [0:63];
    task put16(input integer at, input [15:0] v); begin f[at] = v[15:8]; f[at + 1] = v[7:0]; end endtask
    task put32(input integer at, input [31:0] v); begin put16(at, v[31:16]); put16(at + 2, v[15:0]); end endtask
    task put48(input integer at, input [47:0] v); begin put16(at, v[47:32]); put32(at + 2, v[31:0]); end endtask
    task send(input [7:0] cmd, input [31:0] arg, input [15:0] size, input [15:0] from);
        integer i;
        reg [31:0] c, fcs;
        begin
            for (i = 0; i < 60; i = i + 1) f[i] = 8'd0;
            put48(0, MAC); put48(6, mac_of(from)); put16(12, 16'h0800);
            f[14] = 8'h45; put16(16, 16'd39); put16(20, 16'h4000); f[22] = 8'd64; f[23] = 8'h11;
            put32(26, ip_of(from)); put32(30, IP); put16(34, from); put16(36, PORT); put16(38, 16'd19);
            f[42] = "A"; f[43] = "C"; f[44] = "Z"; f[45] = "1"; f[46] = cmd; put32(47, arg); put16(51, size);
            c = 32'hFFFFFFFF;
            for (i = 0; i < 60; i = i + 1) c = crc_next(c, f[i]);
            fcs = ~c;
            for (i = 0; i < 8; i = i + 1) begin @(negedge eclk); rx_dv = 1'b1; rxd = (i == 7) ? 8'hD5 : 8'h55; end
            for (i = 0; i < 60; i = i + 1) begin @(negedge eclk); rxd = f[i]; end
            for (i = 0; i < 4; i = i + 1) begin @(negedge eclk); rxd = fcs[8 * i +: 8]; end
            @(negedge eclk); rx_dv = 1'b0; rxd = 8'd0;
            repeat (12) @(negedge eclk);
        end
    endtask
    // packets to the PCs, by destination port: 40000 = status, 40016 / 40017 = ADB, 40001 = test stream
    reg [7:0]   t [0:1599];
    integer     tlen = 0, n_hdmi = 0, n_adb = 0, n_stream = 0, n_other = 0, sum, i, k;
    reg         tx_d = 1'b0;
    reg [255:0] hdmi_ext = 256'd0, adb_ext_got = 256'd0, other_got = 256'd0, e;
    reg [31:0]  c;
    always @(posedge eclk) begin
        tx_d <= tx_en;
        if (tx_en) begin t[tlen] = txd; tlen = tlen + 1; end
        else if (tx_d) begin
            c = 32'hFFFFFFFF;
            for (i = 8; i < tlen - 4; i = i + 1) c = crc_next(c, t[i]);
            c = ~c;
            if ({t[tlen - 1], t[tlen - 2], t[tlen - 3], t[tlen - 4]} !== c) fail("FCS", 0, c);
            for (i = 0; i < 32; i = i + 1) e[255 - 8 * i -: 8] = t[78 + i];
            if ({t[8], t[9], t[10], t[11], t[12], t[13]} !== mac_of({t[44], t[45]})) fail("destination MAC", t[12], t[45]);
            if ({t[38], t[39], t[40], t[41]} !== ip_of({t[44], t[45]})) fail("destination IP", t[41], ip_of({t[44], t[45]}) & 255);
            sum = 0;
            for (i = 0; i < 10; i = i + 1) sum = sum + {t[22 + 2 * i], t[23 + 2 * i]};
            sum = (sum & 16'hFFFF) + (sum >> 16);
            if (sum != 16'hFFFF) fail("IP checksum", sum, 16'hFFFF);
            case ({t[44], t[45]})
                16'd40000: begin n_hdmi = n_hdmi + 1; hdmi_ext = e; end
                16'd40016: begin n_adb = n_adb + 1; adb_ext_got = e; end
                16'd40017: begin n_other = n_other + 1; other_got = e; end
                16'd40001: n_stream = n_stream + 1;
                default: fail("destination port", {t[44], t[45]}, 40016);
            endcase
            tlen = 0;
        end
    end

    // ---- the program on the PS (register writes 100 ns apart) ----
    reg [47:0] got [0:127];
    integer    n_got = 0;
    reg        auto_take = 1'b1;
    always @(posedge clk50) if (auto_take && emio_i[48] != emio_o[37]) begin
        #35 got[n_got] = {emio_i[31:0], emio_i[47:32]};
        n_got = n_got + 1;
        #100 emio_o[37] = emio_i[48];
        #200;
    end
    task answer(input [255:0] w);
        integer j;
        begin
            for (j = 0; j < 8; j = j + 1) begin
                #100 emio_o[31:0] = w[255 - 32 * j -: 32];
                #100 emio_o[34:32] = j;
                #100 emio_o[35] = ~emio_o[35];
                wait (emio_i[52] == emio_o[35]);
            end
            #100 emio_o[36] = ~emio_o[36];
            wait (emio_i[53] == emio_o[36]);
        end
    endtask
    function [255:0] pattern(input integer n);
        integer j;
        for (j = 0; j < 32; j = j + 1) pattern[255 - 8 * j -: 8] = 8'd17 * n + 8'd5 * j + 8'd3;
    endfunction
    task expect_answer(input integer n);
        integer guard;
        begin
            guard = 0;
            while (n_adb < n && guard < 6000) begin @(posedge eclk); guard = guard + 1; end
            if (n_adb != n) fail("answers", n_adb, n);
            if (adb_ext_got !== pattern(n)) fail("answer content, answer", n, n);
        end
    endtask

    // ---- vid_watch: a frame every 100 clocks, windows of 2000 ----
    reg         w_stable = 1'b0, w_tick = 1'b0, w_done = 1'b0, w_restart = 1'b0;
    reg  [15:0] w_h = 16'd800, w_v = 16'd600;
    wire        w_realign;
    wire [7:0]  w_count;
    integer     w_mode = 0, w_n = 0, w_pulses = 0, w_wide = 0;
    reg         w_realign_q = 1'b0, w_narrow = 1'b0;
    vid_watch #(.WINDOW(2000), .LOST(300)) u_watch (.clk(clk50), .stable(w_stable), .restart(w_restart), .narrow(w_narrow), .frame_tick(w_tick),
        .h_active(w_h), .v_active(w_v), .realign(w_realign), .count(w_count));
    always @(posedge clk50) begin
        w_n <= w_n + 1;
        w_tick <= (w_n % 100 == 0) && w_mode != 3;
        if (w_n % 100 == 0) begin
            w_h <= (w_mode == 1) ? 16'd54 : 16'd800;
            w_v <= (w_mode == 1) ? 16'd24 : (w_mode == 2) ? 16'd300 + w_n[15:0] : 16'd600;
        end
        w_realign_q <= w_realign;
        if (w_realign && !w_realign_q) begin
            w_pulses <= w_pulses + 1;
            w_wide <= 1;
        end else if (w_realign) w_wide <= w_wide + 1;
        if (!w_realign && w_realign_q && w_wide != 16) fail("vid_watch realign width", w_wide, 16);
    end
    task watch(input integer mode, input st, input integer clocks, input integer lo, input integer hi);
        integer p0;
        begin
            w_restart = 1'b1;                       // each part starts with a new window
            w_mode = mode; w_stable = st;
            repeat (4) @(posedge clk50);
            w_restart = 1'b0; p0 = w_pulses;
            repeat (clocks) @(posedge clk50);
            if (w_pulses - p0 < lo || w_pulses - p0 > hi) fail("vid_watch, mode then pulses", 1000 * mode + w_pulses - p0, 1000 * mode + lo);
        end
    endtask
    initial begin
        watch(3, 1'b0, 10000, 0, 0);                // nothing connected
        watch(0, 1'b1, 20000, 1, 1);                // the picture comes: one sweep more after two windows ...
        watch(0, 1'b1, 40000, 0, 0);                // ... and silence
        watch(0, 1'b0, 200, 0, 0);                  // the clock flickers
        watch(0, 1'b1, 20000, 0, 0);
        watch(0, 1'b0, 1000, 0, 0);                 // it is gone and comes back
        watch(0, 1'b1, 20000, 1, 1);
        watch(1, 1'b1, 20000, 9, 10);               // wrong phase: small frames, all alike
        watch(0, 1'b1, 20000, 1, 1);
        watch(2, 1'b1, 20000, 9, 10);               // as many lines never twice
        watch(0, 1'b1, 20000, 1, 1);
        watch(3, 1'b1, 20000, 9, 10);               // a clock but no frames at all
        watch(0, 1'b1, 20000, 1, 1);
        w_narrow = 1'b1;
        watch(0, 1'b1, 40000, 5, 5);                // a narrow eye: five times, not for ever
        w_narrow = 1'b0;
        watch(0, 1'b0, 1000, 0, 0);
        w_narrow = 1'b1;
        watch(0, 1'b1, 8500, 3, 3);                 // after the next loss the count starts again
        w_narrow = 1'b0;
        watch(0, 1'b1, 20000, 0, 0);                // the last sweep gave a good eye
        watch(1, 1'b0, 10000, 0, 0);                // the clock is gone again
        if (w_count != w_pulses) fail("vid_watch count", w_count, w_pulses);
        w_done = 1'b1;
    end

    integer low_clocks;
    initial begin
        repeat (20) @(posedge clk50);
        rst = 1'b0;
        repeat (5) @(posedge clk50);
        if (emio_i[63:54] !== 10'b1010000100) fail("id byte", emio_i[63:54], 10'h284);
        // frames in order, back to back
        for (k = 0; k < 40; k = k + 1) send(8'd16, 32'hA0000000 + k * 32'h010203, 16'h3100 + k, 16'd40016);
        wait (n_got == 40 || errors != 0);
        #100000;
        if (n_got != 40) fail("frames taken", n_got, 40);
        for (k = 0; k < 40; k = k + 1)
            if (got[k] !== {32'hA0000000 + k * 32'h010203, 16'h3100 + k[15:0]}) fail("frame content", got[k][31:0], k);
        // the other commands do not come here
        send(8'd4, 32'd0, 16'd0, 16'd40000);
        #2000 if (n_got != 40) fail("command 4 on the ADB path", n_got, 40);
        // an answer goes to the sender of the frame shown (here still the last one taken)
        answer(pattern(1));
        expect_answer(1);
        // two frames of different senders wait together: each gets its own answer, although the second was already
        // in when the first is answered, and a full-size stream is running
        auto_take = 1'b0;
        send(8'd1, 32'd30, 16'd1472, 16'd40001);
        send(8'd16, 32'h0B0B0B0B, 16'h7701, 16'd40017);
        send(8'd16, 32'h0A0A0A0A, 16'h3102, 16'd40016);
        for (k = 0; k < 2; k = k + 1) begin
            wait (emio_i[48] != emio_o[37]);
            #200 answer(k ? pattern(2) : pattern(77));
            #100 emio_o[37] = emio_i[48];
        end
        #100000;
        if (n_other != 1 || other_got !== pattern(77)) fail("answer to the other sender", n_other, 1);
        if (n_adb != 2 || adb_ext_got !== pattern(2)) fail("answer to the second sender", n_adb, 2);
        auto_take = 1'b1;
        #200000;                                    // the stream ends
        // an HDMI status request around the same time, either order
        for (k = 3; k < 10; k = k + 1) begin
            fork
                answer(pattern(k));
                begin #(300 * k + 700); send(8'd3, 32'd0, 16'd0, 16'd40000); end
            join
            expect_answer(k);
            #60000;
            if (n_hdmi != k - 2) fail("HDMI status packets", n_hdmi, k - 2);
            if (hdmi_ext[255 -: 16] !== 16'd0 && hdmi_ext[255 -: 16] !== 16'd800) fail("HDMI status content", hdmi_ext[255 -: 16], 800);
            if (hdmi_ext[119:112] !== 8'h1A && hdmi_ext[119:112] !== 8'h10) fail("HDMI status flags", hdmi_ext[119:112], 8'h1A);
        end
        // while the longest packets go out back to back
        send(8'd1, 32'd60, 16'd1472, 16'd40001);
        for (k = 10; k < 16; k = k + 1) begin
            fork
                answer(pattern(k));
                begin #(900 * (k - 9)); send(8'd3, 32'd0, 16'd0, 16'd40000); end
            join
            expect_answer(k);
            #45000;
            if (n_hdmi != k - 2) fail("HDMI status packets during the stream", n_hdmi, k - 2);
        end
        if (n_stream < 40) fail("test stream", n_stream, 60);
        // lines: nothing without the key
        emio_o[39:38] = 2'b11;
        #1000 if (adb_low || psw_low) fail("pulled without the key", {psw_low, adb_low}, 0);
        emio_o[39:38] = 2'b00;
        emio_o[63:48] = 16'hADB1;
        // the chip temperature bit by bit, and the overheating switch
        for (k = 90; k < 106; k = k + 5) begin
            temp_c = k; #200;
            for (tb = 0; tb < 8; tb = tb + 1) begin
                emio_o[43:41] = tb; #200 temp_got[tb] = emio_i[54];
                if (tb == 3) temp_c = 8'd37;                                 // may change meanwhile
            end
            emio_o[43:41] = 3'd0;
            if (temp_got != k) fail("temperature", temp_got, k);
        end
        if (cool) fail("receiver on", cool, 0);
        emio_o[40] = 1'b1; #200 if (!cool) fail("receiver off", cool, 1);
        emio_o[63:48] = 16'h0000; #200 if (cool) fail("receiver on without the key", cool, 0);
        emio_o[63:48] = 16'hADB1; emio_o[40] = 1'b0; #200 if (cool) fail("receiver on again", cool, 0);
        #500 emio_o[38] = 1'b1;
        #1000 if (!adb_low || psw_low) fail("ADB pulled", {psw_low, adb_low}, 1);
        if (emio_i[49] !== 1'b0) fail("the low is seen", emio_i[49], 0);
        emio_o[38] = 1'b0;
        #1000 if (adb_low || emio_i[49] !== 1'b1) fail("ADB let go", {emio_i[49], adb_low}, 2);
        if (emio_i[51]) fail("not cut", emio_i[51], 0);
        // the guard
        emio_o[38] = 1'b1;
        low_clocks = 0;
        wait (adb_low);
        while (adb_low && low_clocks < 5000) begin @(posedge clk50); low_clocks = low_clocks + 1; end
        if (low_clocks < 1990 || low_clocks > 2010) fail("guard, clocks low", low_clocks, 2000);
        #100000 if (adb_low || !emio_i[51]) fail("stays released, cut shown", {emio_i[51], adb_low}, 2);
        emio_o[38] = 1'b0; #500 emio_o[38] = 1'b1; #500;
        if (!adb_low || emio_i[51]) fail("works again", {emio_i[51], adb_low}, 1);
        // losing the key lets go at once
        emio_o[63:48] = 16'h0000; #200;
        if (adb_low) fail("released without the key", adb_low, 0);
        emio_o[63:48] = 16'hADB1; emio_o[38] = 1'b0;
        emio_o[39] = 1'b1;
        #50000 if (!psw_low || emio_i[50] !== 1'b0) fail("PSW pulled", psw_low, 1);
        #60000 if (psw_low) fail("PSW guard", psw_low, 0);
        emio_o[39] = 1'b0;
        // filter: 0.2 us is ignored, 0.5 us is not
        #1000 adb_ext = 1'b0; #200 adb_ext = 1'b1;
        #1000 if (emio_i[49] !== 1'b1) fail("glitch ignored", emio_i[49], 1);
        adb_ext = 1'b0; #500 if (emio_i[49] !== 1'b0) fail("low after 0.5 us", emio_i[49], 0);
        adb_ext = 1'b1; #500 if (emio_i[49] !== 1'b1) fail("high again", emio_i[49], 1);
        // the cable is pulled (no Ethernet clock): frames already in are still handed over, the lines still work
        auto_take = 1'b0;
        send(8'd16, 32'h01020304, 16'h0506, 16'd40016);
        send(8'd16, 32'h11121314, 16'h1516, 16'd40016);
        repeat (6) @(posedge eclk);
        eth_run = 1'b0;
        auto_take = 1'b1;
        #150000 if (n_got != 42 || got[41] !== 48'h1112_1314_1516) fail("frames without the Ethernet clock", n_got, 42);
        emio_o[38] = 1'b1; #500 if (!adb_low) fail("line without the Ethernet clock", adb_low, 1);
        emio_o[38] = 1'b0;
        wait (w_done);
        if (errors == 0) $display("ACZ_TB_PASS");
        else             $display("ACZ_TB_FAIL errors=%0d", errors);
        $finish;
    end
    initial begin
        #50_000_000;
        $display("ACZ_TB_FAIL timeout");
        errors = errors + 1;
        $finish;
    end
endmodule
