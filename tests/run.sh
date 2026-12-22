#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
VERILATOR=${VERILATOR:-verilator}
"$VERILATOR" --cc --exe --build -j 4 src/spi_interface.sv tests/spi.cpp
obj_dir/Vspi_interface
"$VERILATOR" --cc --exe --build -j 4 src/spectrum.sv tests/fft.cpp
obj_dir/Vspectrum
"$VERILATOR" --lint-only --top-module top -Wno-fatal $(sed -n 's/.*path="\([^"]*\.s\?v\)".*enable="1".*/\1/p' Magpie-RX-FPGA.gprj)
