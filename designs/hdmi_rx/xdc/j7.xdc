## ACZ7015 HDMI input on connector J7 (HDMI_2, bank 34 at 3.3 V), shared by hdmi_rx and hdmi_sample.
## Pins: base-board schematic sheet 08_HDMI_2 (each TMDS line has a 49.9 ohm pull-up to 3.3 V at the connector,
## HPD 10k to GND, DDC only 10k pull-ups to 5 V, +5V tied to the board's 5 V); P/N roles checked with Vivado's
## PIN_FUNC (T2 = IO_L13P_T2_MRCC_34). Also the 50 MHz board clock and the two core-board LEDs.
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]

set_property -dict {PACKAGE_PIN L5 IOSTANDARD LVCMOS33} [get_ports sys_clk_50m]
create_clock -period 20.000 -name sys_clk_50m [get_ports sys_clk_50m]

set_property -dict {PACKAGE_PIN P7 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN R7 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_false_path -to [get_ports {led[*]}]

set_property -dict {PACKAGE_PIN T2 IOSTANDARD TMDS_33} [get_ports tmds_clk_p]
set_property -dict {PACKAGE_PIN T1 IOSTANDARD TMDS_33} [get_ports tmds_clk_n]
set_property -dict {PACKAGE_PIN N6 IOSTANDARD TMDS_33} [get_ports {tmds_d_p[0]}]
set_property -dict {PACKAGE_PIN N5 IOSTANDARD TMDS_33} [get_ports {tmds_d_n[0]}]
set_property -dict {PACKAGE_PIN M8 IOSTANDARD TMDS_33} [get_ports {tmds_d_p[1]}]
set_property -dict {PACKAGE_PIN M7 IOSTANDARD TMDS_33} [get_ports {tmds_d_n[1]}]
set_property -dict {PACKAGE_PIN K7 IOSTANDARD TMDS_33} [get_ports {tmds_d_p[2]}]
set_property -dict {PACKAGE_PIN L7 IOSTANDARD TMDS_33} [get_ports {tmds_d_n[2]}]
