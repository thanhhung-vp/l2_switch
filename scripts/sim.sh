#!/usr/bin/env bash
#------------------------------------------------------------------------------
# Chay 1 testbench.
#   scripts/sim.sh <tb_name> [xsim|iverilog|verilator]
#   vd: scripts/sim.sh tb_axis_rx xsim
# Mac dinh: xsim neu co Vivado trong PATH, roi den iverilog, roi verilator.
# Chay tu thu muc goc du an. Output: build/<sim>/<tb_name>/
#------------------------------------------------------------------------------
set -euo pipefail
cd "$(dirname "$0")/.."

TB=${1:?"usage: scripts/sim.sh <tb_name> [xsim|iverilog|verilator]"}
if [ $# -ge 2 ]; then SIM=$2
elif command -v xvlog    >/dev/null 2>&1; then SIM=xsim
elif command -v iverilog >/dev/null 2>&1; then SIM=iverilog
else SIM=verilator; fi

TB_FILE=tb/${TB}.v
[ -f "$TB_FILE" ] || { echo "Khong tim thay $TB_FILE"; exit 2; }

ROOT=$PWD
SRCS="$(grep -hv '^\s*#' scripts/rtl_files.f scripts/tb_files.f | xargs) $TB_FILE"
OUT=build/$SIM/$TB
mkdir -p "$OUT"

case "$SIM" in
  xsim)
    ( cd "$OUT"
      xvlog -i "$ROOT/rtl" -i "$ROOT/tb/common" $(for f in $SRCS; do echo "$ROOT/$f"; done) > xvlog.log
      xelab -debug typical "$TB" -s "${TB}_sim" > xelab.log
      xsim "${TB}_sim" -R ) | tee "$OUT/sim.log"
    ;;
  iverilog)
    iverilog -g2005 -I rtl -I tb/common -s "$TB" -o "$OUT/$TB.vvp" $SRCS
    vvp -n "$OUT/$TB.vvp" | tee "$OUT/sim.log"
    ;;
  verilator)
    verilator --binary --timing -j 0 --default-language 1364-2005 \
      -Irtl -Itb/common -Wno-fatal -Wno-lint -Wno-style \
      --top-module "$TB" --Mdir "$OUT/obj" -o "$TB" $SRCS > "$OUT/build.log" 2>&1 \
      || { cat "$OUT/build.log"; exit 1; }
    "$OUT/obj/$TB" | tee "$OUT/sim.log"
    ;;
  *) echo "Simulator khong ho tro: $SIM"; exit 2 ;;
esac

grep -q "\*\*\* .*: PASS \*\*\*" "$OUT/sim.log"
