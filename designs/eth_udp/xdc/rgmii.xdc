## PL Ethernet port of the ACZ7015 (RTL8211F, RGMII).
## Pins are the vendor's (UDP examples = master acz7015.xdc), checked against the schematics. All RGMII pins are in
## bank 13, whose voltage follows jumper P5: it must sit at 3V3 (the PHY is strapped for 3.3 V I/O).
## The PHY reset pin U1 is in bank 34.

## 125 MHz receive clock from the PHY on Y14 (MRCC); the clock IP derives the shifted system clock from it.
set_property -dict {PACKAGE_PIN Y14 IOSTANDARD LVCMOS33} [get_ports rgmii_rxc]
create_clock -period 8.000 -name rgmii_rxc [get_ports rgmii_rxc]

set_property -dict {PACKAGE_PIN W13 IOSTANDARD LVCMOS33} [get_ports {rgmii_rxd[0]}]
set_property -dict {PACKAGE_PIN W12 IOSTANDARD LVCMOS33} [get_ports {rgmii_rxd[1]}]
set_property -dict {PACKAGE_PIN Y13 IOSTANDARD LVCMOS33} [get_ports {rgmii_rxd[2]}]
set_property -dict {PACKAGE_PIN Y12 IOSTANDARD LVCMOS33} [get_ports {rgmii_rxd[3]}]
set_property -dict {PACKAGE_PIN Y15 IOSTANDARD LVCMOS33} [get_ports rgmii_rx_ctl]

set_property -dict {PACKAGE_PIN U18 IOSTANDARD LVCMOS33} [get_ports rgmii_txc]
set_property -dict {PACKAGE_PIN U16 IOSTANDARD LVCMOS33} [get_ports {rgmii_txd[0]}]
set_property -dict {PACKAGE_PIN T16 IOSTANDARD LVCMOS33} [get_ports {rgmii_txd[1]}]
set_property -dict {PACKAGE_PIN U14 IOSTANDARD LVCMOS33} [get_ports {rgmii_txd[2]}]
set_property -dict {PACKAGE_PIN U13 IOSTANDARD LVCMOS33} [get_ports {rgmii_txd[3]}]
set_property -dict {PACKAGE_PIN U17 IOSTANDARD LVCMOS33} [get_ports rgmii_tx_ctl]

set_property -dict {PACKAGE_PIN U1  IOSTANDARD LVCMOS33} [get_ports eth_rstn]
set_property -dict {PACKAGE_PIN U11 IOSTANDARD LVCMOS33} [get_ports eth_mdc]

## Receive timing. The PHY delays its clock (RXDLY strap), so data is centred on both clock edges; the RTL8211F
## data sheet guarantees data valid at least 1.2 ns before and after each edge (TsetupT / TholdT).
## Template "center-aligned DDR source-synchronous input": data for one edge is launched by the opposite edge.
## The IDDR samples with the MMCM output, which is shifted against rgmii_rxc, so the capture edge is one period
## later than the default pairing (multicycle 2). clk_out1_clk_eth exists only once the clock IP is linked:
## synthesis warns that it matches no clock (Vivado 12-627); the routed design is where it applies.
set rx_in [get_ports {rgmii_rxd[*] rgmii_rx_ctl}]
set_input_delay -clock rgmii_rxc -max 2.800 $rx_in
set_input_delay -clock rgmii_rxc -min 1.200 $rx_in
set_input_delay -clock rgmii_rxc -clock_fall -max 2.800 -add_delay $rx_in
set_input_delay -clock rgmii_rxc -clock_fall -min 1.200 -add_delay $rx_in
set_multicycle_path -setup 2 -rise_from [get_clocks rgmii_rxc] -rise_to [get_clocks clk_out1_clk_eth]
set_multicycle_path -setup 2 -fall_from [get_clocks rgmii_rxc] -fall_to [get_clocks clk_out1_clk_eth]

## Transmit: clock and data leave edge-aligned from ODDRs, the PHY adds the clock delay (TXDLY strap).
set_false_path -to [get_ports {rgmii_txd[*] rgmii_tx_ctl rgmii_txc eth_rstn eth_mdc}]
