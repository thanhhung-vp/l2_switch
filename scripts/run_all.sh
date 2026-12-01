#!/usr/bin/env bash
# Chay tat ca testbench trong tb/ va tong ket. scripts/run_all.sh [xsim|verilator]
cd "$(dirname "$0")/.."
fail=0
for f in tb/tb_*.sv; do
  tb=$(basename "$f" .sv)
  if scripts/sim.sh "$tb" "$@" > /dev/null 2>&1; then echo "PASS  $tb"; else echo "FAIL  $tb"; fail=1; fi
done
exit $fail
