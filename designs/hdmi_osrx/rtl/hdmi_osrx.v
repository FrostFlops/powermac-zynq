// HDMI input on J7 through the oversampling receiver (tmds_osrx_rx): the four pairs are sampled at 2.4 GS/s with
// the board's own clock (tmds_sampler2: both outputs of each differential receiver, one of them 0.39 ns later),
// tmds_osrx cuts every period of the TMDS clock into its ten bits and reads each data pair at a per-lane phase,
// tmds_core aligns (phase and bit offset per lane), decodes and deskews on a 75 MHz clock, and the picture goes to
// the PC over the PL Ethernet port (hdmi_eth.v, 192.168.1.50, UDP port 5000, designs/hdmi_rx/host/hdmi_view.py).
// Meant for sources whose clock jitters together with the data faster than an MMCM follows (the VGA-to-HDMI
// converter of 2026-12-18). Pixel clocks from 25 to 75 MHz (tmds_osrx takes
// periods of 24 to 96 samples, and the core at most one word per 75 MHz clock; at 51 MHz the sampler gives 4.66
// samples per bit).
// The same picture goes to the 800x480 panel on J5 (lcd_view.v, without a frame buffer).
// The VIO core shows the status and takes commands (realign, eq_off, rx_stop); the ILA holds the four pairs at 2.4 GS/s,
// sixteen samples per row, bit 15 the oldest.
// LED D0 (P7): all three lanes aligned. LED D1 (R7): the panel shows a picture.
// ADB for the Power Mac: the PC's keyboard and mouse frames (UDP command 16) go through adb_bridge.v to the program
// on the PS (designs/osrx_boot), which poses as the ADB devices on adb_data / adb_psw (GPIO0 pins 31 / 32, through a
// level shifter; see mac_adb/README.md). Without that program both lines stay released.
// Part of the ACZ7015 repository, GPL-3.0.
`timescale 1ns / 1ps
`default_nettype none

module hdmi_osrx (
    input  wire        sys_clk_50m,
    output wire [15:0] lcd_data,                    // RGB565 to the panel on J5 (and the SiI9022A of J6, not set up here)
    output wire        lcd_de,
    output wire        lcd_hs,
    output wire        lcd_vs,
    output wire        lcd_pclk,
    output wire        lcd_bl,
    input  wire        tmds_clk_p,
    input  wire        tmds_clk_n,
    input  wire [2:0]  tmds_d_p,
    input  wire [2:0]  tmds_d_n,
    input  wire        rgmii_rxc,
    input  wire [3:0]  rgmii_rxd,
    input  wire        rgmii_rx_ctl,
    output wire        rgmii_txc,
    output wire [3:0]  rgmii_txd,
    output wire        rgmii_tx_ctl,
    output wire        eth_rstn,
    output wire        eth_mdc,
    inout  wire        adb_data,                    // open drain
    inout  wire        adb_psw,                     // open drain
    output wire [1:0]  led
);
    wire clk50;
    BUFG u_bufg50 (.I(sys_clk_50m), .O(clk50));
    // the receiver and the panel stop with their clocks: when the program on the PS finds the chip too hot
    // (designs/osrx_boot/src/temp_guard.c), or by hand (VIO rx_stop). The board clock and the network go on.
    wire cool, rx_stop;
    reg  rx_off = 1'b0;
    always @(posedge clk50) rx_off <= cool || rx_stop;
    wire fb, pclk_u, clk600_u, clk150_u, clk75_u, ref_u, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD(20.0),
        .CLKFBOUT_MULT_F(24.0),                     // VCO 1200 MHz
        .DIVCLK_DIVIDE(1),
        .CLKOUT0_DIVIDE_F(30.0),                    // 40 MHz pixel clock of the panel
        .CLKOUT1_DIVIDE(2),                         // 600 MHz sample clock (both edges: 1.2 GS/s)
        .CLKOUT2_DIVIDE(8),                         // 150 MHz word clock
        .CLKOUT3_DIVIDE(16),                        // 75 MHz for the decoder and everything after it
        .CLKOUT4_DIVIDE(6)                          // 200 MHz IDELAYCTRL reference
    ) u_mmcm (
        .CLKIN1(clk50), .CLKFBIN(fb), .CLKFBOUT(fb), .CLKFBOUTB(),
        .CLKOUT0(pclk_u), .CLKOUT0B(), .CLKOUT1(clk600_u), .CLKOUT1B(), .CLKOUT2(clk150_u), .CLKOUT2B(),
        .CLKOUT3(clk75_u), .CLKOUT3B(), .CLKOUT4(ref_u), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(locked), .PWRDWN(1'b0), .RST(rx_off)
    );
    wire pclk, clk600, clk;
    BUFG u_bufgp   (.I(pclk_u),   .O(pclk));
    BUFG u_bufg600 (.I(clk600_u), .O(clk600));
    BUFG u_bufg150 (.I(clk150_u), .O(clk));
    wire vclk;                                      // 75 MHz
    BUFG u_bufg75  (.I(clk75_u),  .O(vclk));
    wire refclk;
    BUFG u_bufgref (.I(ref_u),    .O(refclk));

    // ---- J7: 2.4 GS/s samples (150 MHz words), the oversampling receiver, decoder on vclk ----
    wire [15:0] q_clk, q_d0, q_d1, q_d2;
    wire [7:0]  p_clk, p_d0, p_d1, p_d2;
    wire ready;
    tmds_sampler2 u_smp (
        .clk600(clk600), .clk150(clk), .refclk(refclk), .locked(locked),
        .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n),
        .q_clk(q_clk), .q_d0(q_d0), .q_d1(q_d1), .q_d2(q_d2), .p_clk(p_clk), .p_d0(p_d0), .p_d1(p_d1),
        .p_d2(p_d2), .ready(ready)
    );
    // start: once, about 3.5 ms after the sampler is ready, while the VIO asks, and when vid_watch finds no picture
    wire realign, watch_realign;
    wire [7:0] n_realign;
    (* ASYNC_REG = "TRUE" *) reg ra1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg ra2 = 1'b0;
    reg        vready = 1'b0;
    reg [17:0] up = 18'd0;
    reg        start = 1'b0;
    always @(posedge vclk) begin
        ra1 <= realign;
        ra2 <= ra1;
        vready <= ready;
        if (!vready) up <= 18'd0;
        else if (up != 18'h3FFFF) up <= up + 18'd1;
        start <= ra2 || watch_realign || (vready && up >= 18'h3FF00 && up != 18'h3FFFF);
    end
    // the echo canceller tmds_eq switches itself per lane (eq_on); VIO eq_off = 1 keeps it off
    wire       eq_off;
    wire [2:0] eq_on_r;
    (* ASYNC_REG = "TRUE" *) reg eq1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg eq2 = 1'b0;
    always @(posedge vclk) begin eq1 <= eq_off; eq2 <= eq1; end
    wire [31:0] n_edges_r, n_rejected_r, n_long_r, n_over_r, n_restart_r;
    wire        fe_stable;
    wire [11:0] period16_r;
    wire        pce, de, hs, vs;
    wire [2:0]  aligned, lane_de, lane_valid;
    wire [14:0] eye_tap_r;
    wire [11:0] eye_off_r;
    wire [17:0] eye_width_r;
    wire [95:0] good_map_r, errors_r;
    wire [47:0] sweeps_r;
    wire [7:0]  skew0_r, skew2_r, red, green, blue;
    wire [95:0] fixes_r;
    // 2^19 words (0.8 frame at 800x600) per phase of a sweep: with shorter windows every phase sees another part of the
    // picture, and the errors depend on the picture (2^18: good and bad phases alternated, eyes of one phase). A sweep
    // takes 0.34 s, twice that with tmds_eq_auto's second one: inside the 0.89 s vid_watch waits for a picture.
    // DE_MIN: an island and 30 unread tokens behind it made lines of 66 words now and then (short cable, 2026-12-22)
    tmds_osrx_rx #(.WINDOW_LOG2(19), .DE_MIN(128)) u_rx (
        .clk(clk), .q_clk(q_clk), .q_d0(q_d0), .q_d1(q_d1), .q_d2(q_d2),
        .n_edges(n_edges_r), .n_rejected(n_rejected_r), .n_long(n_long_r), .n_restart(n_restart_r),
        .period16(period16_r), .stable(fe_stable), .n_over(n_over_r),
        .pclk(vclk), .start(start), .hold(!vready), .eq_off(eq2), .eq_on(eq_on_r), .pce(pce), .de(de), .hs(hs), .vs(vs),
        .red(red), .green(green), .blue(blue), .lane_de(lane_de), .lane_valid(lane_valid),
        .aligned(aligned), .eye_tap(eye_tap_r), .eye_off(eye_off_r), .eye_width(eye_width_r),
        .good_map(good_map_r), .sweeps(sweeps_r), .errors(errors_r), .skew0(skew0_r), .skew2(skew2_r),
        .fixes(fixes_r)
    );
    wire        frame_tick;
    wire [15:0] h_period_r, h_active_r, v_active_r, hs_period_r, hs_high_r, frames_r;
    wire [31:0] frame_clocks_r, vs_period_r, vs_high_r;
    vid_measure u_meas (
        .clk(vclk), .ce(pce), .de(de), .hs(hs), .vs(vs), .frame_tick(frame_tick), .h_period(h_period_r),
        .h_active(h_active_r), .v_active(v_active_r), .frame_clocks(frame_clocks_r), .hs_period(hs_period_r),
        .hs_high(hs_high_r), .vs_period(vs_period_r), .vs_high(vs_high_r), .frames(frames_r)
    );

    // an eye of fewer than three phases on any lane
    wire eye_narrow = eye_width_r[5:0] < 6'd3 || eye_width_r[11:6] < 6'd3 || eye_width_r[17:12] < 6'd3;
    vid_watch u_watch (
        .clk(vclk), .stable(fe_stable), .restart(ra2 || !vready), .narrow(eye_narrow), .frame_tick(frame_tick), .h_active(h_active_r),
        .v_active(v_active_r), .realign(watch_realign), .count(n_realign)
    );

    // ---- the picture to the PL Ethernet port ----
    wire eclk, elocked, erst;
    rgmii_clk u_eclk (.clk50(clk50), .rgmii_rxc(rgmii_rxc), .clk(eclk), .locked(elocked), .rst(erst), .relocks());
    assign eth_rstn = 1'b1;
    assign eth_mdc  = 1'b0;
    wire [7:0] gmii_rxd, gmii_txd;
    wire       gmii_rx_dv, rx_ctl_fall, gmii_tx_en, eframe_ok, video_on;
    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : g_rxd
            IDDR #(.DDR_CLK_EDGE("SAME_EDGE_PIPELINED"), .INIT_Q1(1'b0), .INIT_Q2(1'b0), .SRTYPE("SYNC")) u_iddr (
                .Q1(gmii_rxd[gi]), .Q2(gmii_rxd[gi + 4]), .C(eclk), .CE(1'b1), .D(rgmii_rxd[gi]), .R(1'b0), .S(1'b0)
            );
            ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_oddr (
                .Q(rgmii_txd[gi]), .C(eclk), .CE(1'b1), .D1(gmii_txd[gi]), .D2(gmii_txd[gi + 4]), .R(1'b0), .S(1'b0)
            );
        end
    endgenerate
    IDDR #(.DDR_CLK_EDGE("SAME_EDGE_PIPELINED"), .INIT_Q1(1'b0), .INIT_Q2(1'b0), .SRTYPE("SYNC")) u_iddr_ctl (
        .Q1(gmii_rx_dv), .Q2(rx_ctl_fall), .C(eclk), .CE(1'b1), .D(rgmii_rx_ctl), .R(1'b0), .S(1'b0)
    );
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_oddr_ctl (
        .Q(rgmii_tx_ctl), .C(eclk), .CE(1'b1), .D1(gmii_tx_en), .D2(gmii_tx_en), .R(1'b0), .S(1'b0)
    );
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_oddr_clk (
        .Q(rgmii_txc), .C(eclk), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0)
    );
    // invalid words: the colour of the previous pixel (VIO conceal_off = 1 passes everything through)
    wire       conceal_off;
    (* ASYNC_REG = "TRUE" *) reg co1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg co2 = 1'b0;
    always @(posedge vclk) begin co1 <= conceal_off; co2 <= co1; end
    wire       de_c;
    wire [7:0] red_c, green_c, blue_c;
    wire [31:0] replaced_r;
    vid_conceal u_conceal (
        .clk(vclk), .ce(pce), .de(de), .red(red), .green(green), .blue(blue), .valid(lane_valid | {3{co2}}),
        .de_o(de_c), .red_o(red_c), .green_o(green_c), .blue_o(blue_c), .replaced(replaced_r)
    );
    // ---- the picture on the panel ----
    wire bl;
    lcd_view u_lcd (
        .pclk(vclk), .ce(pce), .de(de_c), .red(red_c), .green(green_c), .blue(blue_c), .h_period(h_period_r),
        .v_active(v_active_r), .lclk(pclk), .lcd_hs(lcd_hs), .lcd_vs(lcd_vs), .lcd_de(lcd_de), .lcd_data(lcd_data),
        .lcd_bl(bl)
    );
    assign lcd_bl = bl && !rx_off;
    ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_pclk (
        .Q(lcd_pclk), .C(pclk), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0)
    );
    (* ASYNC_REG = "TRUE" *) reg lo1 = 1'b0;
    (* ASYNC_REG = "TRUE" *) reg lcd_on = 1'b0;
    always @(posedge clk50) begin lo1 <= lcd_bl; lcd_on <= lo1; end
    wire [7:0] temp_c;
    chip_temp u_temp (.clk(clk50), .celsius(temp_c));

    wire         aux_valid, aux_reply;
    wire [47:0]  aux_frame;
    wire [255:0] aux_ext;
    wire [95:0]  aux_from, aux_to;
    hdmi_eth u_eth (
        .clk(eclk), .rst(erst), .gmii_rxd(gmii_rxd), .gmii_rx_dv(gmii_rx_dv), .gmii_txd(gmii_txd),
        .gmii_tx_en(gmii_tx_en), .frame_ok(eframe_ok), .video_on(video_on),
        .pclk(vclk), .ce(pce), .de(de_c), .red(red_c), .green(green_c), .blue(blue_c), .rx_locked(vready),
        .aligned(aligned), .lane_errors(errors_r), .eye_tap(eye_tap_r), .frame_tick(frame_tick),
        .h_period(h_period_r), .h_active(h_active_r), .v_active(v_active_r), .frame_clocks(frame_clocks_r),
        .frames(frames_r), .realigns(n_realign), .aux_valid(aux_valid), .aux_frame(aux_frame), .aux_from(aux_from),
        .aux_reply(aux_reply), .aux_ext(aux_ext), .aux_to(aux_to)
    );

    // ---- ADB: frames from the PC to the program on the PS, its answers back, the two open-drain lines ----
    wire [63:0] emio_i, emio_o;
    wire        adb_low, psw_low;
    adb_bridge u_adb (
        .eclk(eclk), .frame_valid(aux_valid), .frame(aux_frame), .frame_from(aux_from),
        .reply_req(aux_reply), .reply_ext(aux_ext), .reply_to(aux_to),
        .clk50(clk50), .emio_i(emio_i), .emio_o(emio_o), .temp_c(temp_c), .cool(cool),
        .adb_in(adb_data), .adb_low(adb_low), .psw_in(adb_psw), .psw_low(psw_low)
    );
    assign adb_data = adb_low ? 1'b0 : 1'bz;
    assign adb_psw  = psw_low ? 1'b0 : 1'bz;
    ps7_emio u_ps7 (.emio_i(emio_i), .emio_o(emio_o));

    // ---- status to the board clock for the VIO: once per frame, or every 2^21 clocks (the front end's counters
    // come from the 150 MHz clock of the same MMCM) ----
    reg [20:0] slow = 21'd0;
    always @(posedge vclk) slow <= slow + 21'd1;
    localparam integer WB = 3 + 2 + 32 * 6 + 96 + 12 + 3 + 15 + 12 + 18 + 96 + 48 + 96 + 16 + 16 * 3 + 32 + 16 * 2 + 32 * 2 + 16;
    wire [WB-1:0] bundle_r = {eq_on_r, vready, fe_stable, n_edges_r, n_rejected_r, n_long_r, n_over_r, replaced_r,
                              n_restart_r, fixes_r, period16_r, aligned, eye_tap_r, eye_off_r,
                              eye_width_r, good_map_r, sweeps_r, errors_r, skew2_r, skew0_r, h_period_r,
                              h_active_r, v_active_r, frame_clocks_r, hs_period_r, hs_high_r, vs_period_r,
                              vs_high_r, frames_r};
    wire [WB-1:0] bundle;
    cdc_bundle #(.W(WB)) u_cdc (.src_clk(vclk), .tick(frame_tick || slow == 21'd0), .din(bundle_r), .dst_clk(clk50),
                                .dout(bundle), .updated());
    wire [2:0]  eq_on;
    wire        rx_ready;
    wire [31:0] n_edges, n_rejected, n_long, n_over, replaced, n_restart, fix0, fix1, fix2;
    wire        rx_stable;
    wire [11:0] period16;
    wire [2:0]  lanes_aligned;
    wire [14:0] eye_tap;
    wire [11:0] eye_off;
    wire [17:0] eye_width;
    wire [31:0] good_map0, good_map1, good_map2, lane_err0, lane_err1, lane_err2;
    wire [47:0] sweeps;
    wire [15:0] skew, h_period, h_active, v_active, hs_period, hs_high, frames;
    wire [31:0] frame_clocks, vs_period, vs_high;
    assign {eq_on, rx_ready, rx_stable, n_edges, n_rejected, n_long, n_over, replaced, n_restart, fix2, fix1, fix0, period16, lanes_aligned, eye_tap, eye_off, eye_width, good_map2,
            good_map1, good_map0, sweeps, lane_err2, lane_err1, lane_err0, skew, h_period, h_active, v_active,
            frame_clocks, hs_period, hs_high, vs_period, vs_high, frames} = bundle;
    vio_osrx u_vio (
        .clk(clk50),
        .probe_out0(realign), .probe_out1(conceal_off), .probe_out2(eq_off), .probe_out3(rx_stop),
        .probe_in0(lcd_on), .probe_in1(temp_c), .probe_in2(rx_ready), .probe_in3(n_edges),
        .probe_in4(n_rejected), .probe_in5(n_long), .probe_in6(period16), .probe_in7(lanes_aligned),
        .probe_in8(eye_tap), .probe_in9(eye_off), .probe_in10(eye_width), .probe_in11(good_map0),
        .probe_in12(good_map1), .probe_in13(good_map2), .probe_in14(sweeps), .probe_in15(lane_err0),
        .probe_in16(lane_err1), .probe_in17(lane_err2), .probe_in18(skew), .probe_in19(h_period),
        .probe_in20(h_active), .probe_in21(v_active), .probe_in22(frame_clocks), .probe_in23(hs_period),
        .probe_in24(hs_high), .probe_in25(vs_period), .probe_in26(vs_high), .probe_in27(frames),
        .probe_in28(n_over), .probe_in29(replaced), .probe_in30(n_restart), .probe_in31(rx_stable),
        .probe_in32(fix0), .probe_in33(fix1), .probe_in34(fix2), .probe_in35(eq_on)
    );

    // ---- the 2.4 GS/s samples into an ILA ----
    reg [15:0] s_clk = 16'd0, s_d0 = 16'd0, s_d1 = 16'd0, s_d2 = 16'd0;
    always @(posedge clk) begin
        s_clk <= q_clk;
        s_d0  <= q_d0;
        s_d1  <= q_d1;
        s_d2  <= q_d2;
    end
    ila_osrx u_ila (.clk(clk), .probe0(s_clk), .probe1(s_d0), .probe2(s_d1), .probe3(s_d2));

    assign led = {lcd_on, &aligned};
endmodule

`default_nettype wire
