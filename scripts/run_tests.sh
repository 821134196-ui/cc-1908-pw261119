#!/usr/bin/env bash
# Build and run the half-duplex UART self-checking testbench, then run the
# Yosys synthesis / latch check.  Requires iverilog (>= 11) and yosys.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"
out="${TMPDIR:-/tmp}/half_duplex_uart_tb.vvp"

echo "== compile =="
iverilog -g2005 -Wall -o "$out" \
    tb/tb_half_duplex_uart.v \
    rtl/half_duplex_uart.v

echo "== simulate =="
vvp "$out"

echo "== parameter smoke test (7N2, 2-bit guard) =="
param_out="${TMPDIR:-/tmp}/half_duplex_uart_param.vvp"
iverilog -g2005 -o "$param_out" tb/tb_half_duplex_uart_param.v rtl/half_duplex_uart.v
vvp "$param_out" | tail -3

echo "== synthesize (latch check) =="
yosys -q -s scripts/synth.ys
echo "== synthesizable, no latches =="
