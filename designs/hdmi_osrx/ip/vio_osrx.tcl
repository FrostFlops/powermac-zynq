# VIO core of hdmi_osrx. Source it with ip_dir set to a folder for the IP.
# Output probes: 0 realign (one bit, use --pulse), 1 conceal_off (1: no error concealment), 2 eq_off (1: echo canceller never on), 3 rx_stop (1: receiver and panel off).
# Input probes: 0 lcd_on (the panel has a picture) 1 temp_c (chip, degrees C) 2 rx_ready 3 n_edges 4 n_rejected 5 n_long 6 period16 7 lanes_aligned 8 eye_tap 9 eye_off 10 eye_width 11 good_map0 12 good_map1 13 good_map2 14 sweeps 15 lane_err0 16 lane_err1 17 lane_err2 18 skew 19 h_period 20 h_active 21 v_active 22 frame_clocks 23 hs_period 24 hs_high 25 vs_period 26 vs_high 27 frames 28 n_over 29 replaced 30 n_restart 31 rx_stable 32 fix0 33 fix1 34 fix2 35 eq_on (lanes with the echo canceller on)
create_ip -name vio -vendor xilinx.com -library ip -module_name vio_osrx -dir $ip_dir
set_property -dict [list \
    CONFIG.C_NUM_PROBE_OUT {4} \
    CONFIG.C_PROBE_OUT0_WIDTH {1} CONFIG.C_PROBE_OUT0_INIT_VAL {0x0} \
    CONFIG.C_PROBE_OUT1_WIDTH {1} CONFIG.C_PROBE_OUT1_INIT_VAL {0x0} \
    CONFIG.C_PROBE_OUT2_WIDTH {1} CONFIG.C_PROBE_OUT2_INIT_VAL {0x0} \
    CONFIG.C_PROBE_OUT3_WIDTH {1} CONFIG.C_PROBE_OUT3_INIT_VAL {0x0} \
    CONFIG.C_NUM_PROBE_IN {36} \
    CONFIG.C_PROBE_IN0_WIDTH {1} \
    CONFIG.C_PROBE_IN1_WIDTH {8} \
    CONFIG.C_PROBE_IN2_WIDTH {1} \
    CONFIG.C_PROBE_IN3_WIDTH {32} \
    CONFIG.C_PROBE_IN4_WIDTH {32} \
    CONFIG.C_PROBE_IN5_WIDTH {32} \
    CONFIG.C_PROBE_IN6_WIDTH {12} \
    CONFIG.C_PROBE_IN7_WIDTH {3} \
    CONFIG.C_PROBE_IN8_WIDTH {15} \
    CONFIG.C_PROBE_IN9_WIDTH {12} \
    CONFIG.C_PROBE_IN10_WIDTH {18} \
    CONFIG.C_PROBE_IN11_WIDTH {32} \
    CONFIG.C_PROBE_IN12_WIDTH {32} \
    CONFIG.C_PROBE_IN13_WIDTH {32} \
    CONFIG.C_PROBE_IN14_WIDTH {48} \
    CONFIG.C_PROBE_IN15_WIDTH {32} \
    CONFIG.C_PROBE_IN16_WIDTH {32} \
    CONFIG.C_PROBE_IN17_WIDTH {32} \
    CONFIG.C_PROBE_IN18_WIDTH {16} \
    CONFIG.C_PROBE_IN19_WIDTH {16} \
    CONFIG.C_PROBE_IN20_WIDTH {16} \
    CONFIG.C_PROBE_IN21_WIDTH {16} \
    CONFIG.C_PROBE_IN22_WIDTH {32} \
    CONFIG.C_PROBE_IN23_WIDTH {16} \
    CONFIG.C_PROBE_IN24_WIDTH {16} \
    CONFIG.C_PROBE_IN25_WIDTH {32} \
    CONFIG.C_PROBE_IN26_WIDTH {32} \
    CONFIG.C_PROBE_IN27_WIDTH {16} \
    CONFIG.C_PROBE_IN28_WIDTH {32} \
    CONFIG.C_PROBE_IN29_WIDTH {32} \
    CONFIG.C_PROBE_IN30_WIDTH {32} \
    CONFIG.C_PROBE_IN31_WIDTH {1} \
    CONFIG.C_PROBE_IN32_WIDTH {32} \
    CONFIG.C_PROBE_IN33_WIDTH {32} \
    CONFIG.C_PROBE_IN34_WIDTH {32} \
    CONFIG.C_PROBE_IN35_WIDTH {3} \
] [get_ips vio_osrx]
