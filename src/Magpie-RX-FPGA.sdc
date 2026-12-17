//Copyright (C)2014-2026 GOWIN Semiconductor Corporation.
//All rights reserved.
//File Title: Timing Constraints file
//Tool Version: V1.9.11.01 (64-bit) 
//Created Time: 2026-12-17 08:56:15
create_clock -name clk_70M -period 14.172 -waveform {0 7.086} [get_nets {clk_70M}]
create_clock -name clk_50M -period 20 -waveform {0 10} [get_ports {clk_50M}]
create_clock -name spi_sck -period 27.778 -waveform {0 13.889} [get_ports {spi_sck}]
create_generated_clock -name clk_441k -source [get_nets {clk_70M}] -master_clock clk_70M -edges {1 3 321} [get_nets {inst_downsampler/clk_441k}]
create_generated_clock -name clk_44k -source [get_nets {inst_downsampler/clk_441k}] -master_clock clk_441k -edges {1 3 21} [get_nets {clk_44k_Z}]
