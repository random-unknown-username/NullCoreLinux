# HLT-ZYNQ_ZERO (XC7Z010-1CLG400C) pin constraints from HenryTech manual p.17 & p.20

# 50 MHz PL oscillator (X3, Bank 35, 3.3V)
set_property -dict { PACKAGE_PIN K17   IOSTANDARD LVCMOS33 } [get_ports { clk }]
create_clock -add -name sys_clk_pin -period 20.00 -waveform {0 10} [get_ports { clk }]

# PL User LEDs (Bank 34, 3.3V, active HIGH)
set_property -dict { PACKAGE_PIN W13   IOSTANDARD LVCMOS33 } [get_ports { led[0] }]
set_property -dict { PACKAGE_PIN V12   IOSTANDARD LVCMOS33 } [get_ports { led[1] }]
set_property -dict { PACKAGE_PIN U12   IOSTANDARD LVCMOS33 } [get_ports { led[2] }]
set_property -dict { PACKAGE_PIN T12   IOSTANDARD LVCMOS33 } [get_ports { led[3] }]

# PL User Key (Bank 34, 3.3V, pulled up, active LOW)
set_property -dict { PACKAGE_PIN Y16   IOSTANDARD LVCMOS33 } [get_ports { key1 }]
