## ACZ7015 hdmi_osrx (J7 pins, board clock and LEDs in ../hdmi_rx/xdc/j7.xdc). The picture goes to the 800x480 panel on
## J5, RGB565 on the LCD lines of bank 34 (checked against the base-board schematic; the SiI9022A of J6 hangs on the
## same lines and is not set up). Default drive and slew: the lines have no series resistors, and lcd_data[9] (L4) shares a differential pair with the 50 MHz input (L5).
set_property -dict {PACKAGE_PIN M4 IOSTANDARD LVCMOS33} [get_ports {lcd_data[15]}]
set_property -dict {PACKAGE_PIN K5 IOSTANDARD LVCMOS33} [get_ports {lcd_data[14]}]
set_property -dict {PACKAGE_PIN J5 IOSTANDARD LVCMOS33} [get_ports {lcd_data[13]}]
set_property -dict {PACKAGE_PIN K3 IOSTANDARD LVCMOS33} [get_ports {lcd_data[12]}]
set_property -dict {PACKAGE_PIN K4 IOSTANDARD LVCMOS33} [get_ports {lcd_data[11]}]
set_property -dict {PACKAGE_PIN H8 IOSTANDARD LVCMOS33} [get_ports {lcd_data[10]}]
set_property -dict {PACKAGE_PIN L4 IOSTANDARD LVCMOS33} [get_ports {lcd_data[9]}]
set_property -dict {PACKAGE_PIN R8 IOSTANDARD LVCMOS33} [get_ports {lcd_data[8]}]
set_property -dict {PACKAGE_PIN J6 IOSTANDARD LVCMOS33} [get_ports {lcd_data[7]}]
set_property -dict {PACKAGE_PIN J7 IOSTANDARD LVCMOS33} [get_ports {lcd_data[6]}]
set_property -dict {PACKAGE_PIN M3 IOSTANDARD LVCMOS33} [get_ports {lcd_data[5]}]
set_property -dict {PACKAGE_PIN M2 IOSTANDARD LVCMOS33} [get_ports {lcd_data[4]}]
set_property -dict {PACKAGE_PIN L1 IOSTANDARD LVCMOS33} [get_ports {lcd_data[3]}]
set_property -dict {PACKAGE_PIN L2 IOSTANDARD LVCMOS33} [get_ports {lcd_data[2]}]
set_property -dict {PACKAGE_PIN J1 IOSTANDARD LVCMOS33} [get_ports {lcd_data[1]}]
set_property -dict {PACKAGE_PIN J2 IOSTANDARD LVCMOS33} [get_ports {lcd_data[0]}]
set_property -dict {PACKAGE_PIN M1 IOSTANDARD LVCMOS33} [get_ports lcd_pclk]
set_property -dict {PACKAGE_PIN P6 IOSTANDARD LVCMOS33} [get_ports lcd_de]
set_property -dict {PACKAGE_PIN N1 IOSTANDARD LVCMOS33} [get_ports lcd_hs]
set_property -dict {PACKAGE_PIN P1 IOSTANDARD LVCMOS33} [get_ports lcd_vs]
set_property -dict {PACKAGE_PIN P5 IOSTANDARD LVCMOS33} [get_ports lcd_bl]

## Data and syncs leave from I/O-block registers next to the ODDR that forwards the clock: equal clock-to-pad
## delay on every pin, data changing on the rising edge.
set_property IOB TRUE [get_ports {lcd_data[*] lcd_de lcd_hs lcd_vs}]
set_false_path -to [get_ports {lcd_data[*] lcd_de lcd_hs lcd_vs lcd_pclk lcd_bl}]
## lcd_view: from the 75 MHz to the panel's 40 MHz clock go a toggle bit (synchronised) and the line number beside it,
## which is steady for many clocks when it is read; back and to the 50 MHz clock only synchronised bits.
set_max_delay -datapath_only -from [get_clocks -of_objects [get_pins u_mmcm/CLKOUT3]] \
    -to [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]] 20.0
set_false_path -from [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]] -to [get_clocks sys_clk_50m]

## Receiver: the four TMDS pairs (both legs, tmds_sampler2) are sampled by the board's own 600 MHz clock, with no
## timing relation to them. The PL Ethernet clock (rgmii_rxc, pins and timing in ../eth_udp/xdc/rgmii.xdc) is the other clock family; its
## crossings are hdmi_eth's FIFOs and cdc_bundle.
set_false_path -from [get_ports {tmds_clk_p tmds_clk_n tmds_d_p[*] tmds_d_n[*]}]
set_clock_groups -asynchronous -group [get_clocks -include_generated_clocks sys_clk_50m] \
    -group [get_clocks -include_generated_clocks rgmii_rxc]

## ADB data and PSW of the Power Mac (adb_bridge.v) on expansion header GPIO0 (P7, bank 35, 3.3 V): pins 31 and 32,
## next to 3.3 V (29) and GND (30). Open drain, through a BSS138-type level shifter; the Mac pulls the data line up
## with 470 ohm, so about 11 mA flow while it is low: 16 mA drive. The weak pull-ups keep unplugged inputs high.
## No designs that drive GPIO0 (adda_loop, adda_gen) while the adapter hangs there.
set_property -dict {PACKAGE_PIN D7 IOSTANDARD LVCMOS33 DRIVE 16 SLEW SLOW PULLUP TRUE} [get_ports adb_data]
set_property -dict {PACKAGE_PIN D6 IOSTANDARD LVCMOS33 DRIVE 16 SLEW SLOW PULLUP TRUE} [get_ports adb_psw]
set_false_path -to [get_ports {adb_data adb_psw}]
set_false_path -from [get_ports {adb_data adb_psw}]
