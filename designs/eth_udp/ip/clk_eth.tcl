# Clock for the PL Ethernet port: the PHY's 125 MHz RGMII receive
# clock, phase-shifted so that its rising edge samples the receive data. The phase is checked by the input-delay
# constraints in xdc/rgmii.xdc. Swept on 2026-11-22 (receive setup / hold slack in ns from the routed design):
# 56.25: -0.187 / 0.766, 67.5: 0.063 / 0.516, 78.75: 0.313 / 0.266, 90 (the vendor's value): 0.563 / 0.016.
# 78.75 is the balanced point. The reset input is driven by the watchdog in rtl/rgmii_clk.v.
# Source it in an open Vivado project, with ip_dir set to an existing folder for the IP.
create_ip -name clk_wiz -vendor xilinx.com -library ip -module_name clk_eth -dir $ip_dir
set_property -dict [list \
    CONFIG.PRIM_IN_FREQ {125.000} \
    CONFIG.PRIM_SOURCE {Single_ended_clock_capable_pin} \
    CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {125.000} \
    CONFIG.CLKOUT1_REQUESTED_PHASE {78.750} \
    CONFIG.USE_RESET {true} \
    CONFIG.RESET_TYPE {ACTIVE_HIGH} \
] [get_ips clk_eth]
