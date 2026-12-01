#!/usr/bin/env bash
#------------------------------------------------------------------------------
# Chay 1 testbench.
#   scripts/sim.sh <tb_name> [xsim|verilator]
#   vd: scripts/sim.sh tb_axis_rx xsim
# Mac dinh: xsim neu co Vivado trong PATH, nguoc lai verilator.
# Chay tu thu muc goc du an. Output: build/<sim>/<tb_name>/
#------------------------------------------------------------------------------
set -euo pipefail
cd "$(dirname "$0")/.."

TB=${1:?"usage: scripts/sim.sh <tb_name> [xsim|verilator]"}
SIM=${2:-$(command -v xvlog >/dev/null 2>&1 && echo xsim || echo verilator)}
TB_FILE=tb/${TB}.sv
[ -f "$TB_FILE" ] || { echo "Khong tim thay $TB_FILE"; exit 2; }

SRCS=$(cat scripts/rtl_files.f scripts/tb_files.f | grep -v '^\s*#' | xargs)
OUT=build/$SIM/$TB
mkdir -p "$OUT"

case "$SIM" in
  xsim)
    ROOT=$PWD
    cd "$OUT"
    xvlog -sv $(for f in $SRCS $TB_FILE; do echo "$ROOT/$f"; done) > xvlog.log
    xelab -debug typical "$TB" -s "${TB}_sim" > xelab.log
    xsim "${TB}_sim" -R | tee sim.log
    LOG=sim.log
    ;;
  verilator)
    verilator --binary --timing -j 0 --timescale 1ns/1ps \
      -Wno-fatal -Wno-WIDTHTRUNC -Wno-WIDTHEXPAND -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
      --top-module "$TB" --Mdir "$OUT/obj" -o "$TB" $SRCS "$TB_FILE" > "$OUT/build.log" 2>&1 \
      || { cat "$OUT/build.log"; exit 1; }
    "$OUT/obj/$TB" | tee "$OUT/sim.log"
    LOG=$OUT/sim.log
    ;;
  *) echo "Simulator khong ho tro: $SIM"; exit 2 ;;
esac

grep -q "\*\*\* .*: PASS \*\*\*" "$LOG"
