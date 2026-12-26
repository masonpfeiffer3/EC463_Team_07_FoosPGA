#!/bin/bash
# Runs the two wave simulations; the CSV files land in docs/figures/data/.
set -e
cd "$(dirname "$0")/../.."                       # Computer_VerilogRTL
OUT=$PWD/docs/figures/data
mkdir -p build "$OUT"
V="verilator --binary --timing -Wno-fatal -Wno-lint"
$V --Mdir build/wave_move --top-module wave_move rtl/motion/*.v sim/waves/wave_move.v > build/wave_move.log 2>&1 &
$V --Mdir build/wave_link --top-module wave_link rtl/link/*.v sim/waves/wave_link.v > build/wave_link.log 2>&1
wait
cd "$OUT"
../../../build/wave_move/Vwave_move
../../../build/wave_link/Vwave_link
