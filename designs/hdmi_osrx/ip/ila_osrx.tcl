# ILA of hdmi_osrx: the four TMDS pairs at 2.4 GS/s (tmds_sampler2: sixteen samples per 150 MHz cycle, bit 15
# the oldest), 8192 cycles (55 us). Source it with ip_dir set to a folder for the IP.
create_ip -name ila -vendor xilinx.com -library ip -module_name ila_osrx -dir $ip_dir
set_property -dict [list \
    CONFIG.C_NUM_OF_PROBES {4} \
    CONFIG.C_PROBE0_WIDTH {16} \
    CONFIG.C_PROBE1_WIDTH {16} \
    CONFIG.C_PROBE2_WIDTH {16} \
    CONFIG.C_PROBE3_WIDTH {16} \
    CONFIG.C_DATA_DEPTH {8192} \
] [get_ips ila_osrx]
