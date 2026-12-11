#!/usr/bin/env bash
#==============================================================================
# run_all.sh - full verification regression for the humidity percentile module
#
#   1. Build + run tb_scenarios.v  (four mandated cycle-accurate edge cases)
#   2. Build + run tb_bus_cal.v    (bus/pause/miss + calibration hot update)
#   3. Generate independent golden vectors with tools/ref_model.py and replay
#      them through tb_cosim.v, comparing every PUB/RD line
#
# Environment overrides:
#   BUILD_DIR=/path/to/build   (default /tmp/hum_build/regress)
#   SEEDS="1 2 3 4"            (cosim seeds)
#   IVERILOG_PREFIX=/path       (rootless iverilog install prefix, optional)
#
# Exit status is non-zero if ANY check fails.
#==============================================================================
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="${BUILD_DIR:-/tmp/hum_build/regress}"
LOGD="$BUILD/logs"
COSD="$BUILD/cosim"
SEEDS="${SEEDS:-1 2 3 4}"
PY="${PYTHON:-python3}"

mkdir -p "$LOGD" "$COSD"

# --- Toolchain: prefer a rootless local Icarus prefix if present --------------
PREFIX="${IVERILOG_PREFIX:-/tmp/tools-deb/root}"
if [ -x "$PREFIX/usr/bin/iverilog" ]; then
  export PATH="$PREFIX/usr/bin:$PATH"
  export LD_LIBRARY_PATH="$PREFIX/usr/lib/x86_64-linux-gnu:$PREFIX/usr/lib:${LD_LIBRARY_PATH:-}"
fi

if ! command -v iverilog >/dev/null 2>&1; then
  echo "ERROR: iverilog not found. Install Icarus Verilog 11+ (apt-get install iverilog)"
  echo "       or set IVERILOG_PREFIX to a rootless extraction containing usr/bin/iverilog."
  exit 2
fi
if ! command -v vvp >/dev/null 2>&1; then
  echo "ERROR: vvp not found alongside iverilog."
  exit 2
fi
echo "Using $(iverilog -V 2>/dev/null | head -1) at $(command -v iverilog)"

RTL="$ROOT/rtl/cal_pl_table.v $ROOT/rtl/hum_pct_top.v"
FAIL=0

report() { # report <name> <logfile> <banner>
  local name="$1" log="$2" banner="$3"
  if grep -q "$banner" "$log" 2>/dev/null && grep -q "errors=0" "$log" 2>/dev/null; then
    printf '  [PASS] %-22s %s\n' "$name" "$banner"
  else
    printf '  [FAIL] %-22s see %s\n' "$name" "$log"
    FAIL=$((FAIL + 1))
  fi
}

run_directed() { # tb_name tb_file banner
  local name="$1" tb="$2" banner="$3"
  local bin="$BUILD/$name" log="$LOGD/$name.log"
  echo "== build/run $name =="
  if ! iverilog -g2005 -o "$bin" $RTL "$ROOT/tb/$tb" >"$LOGD/$name.compile.log" 2>&1; then
    echo "  [FAIL] $name compile error (see $LOGD/$name.compile.log)"
    cat "$LOGD/$name.compile.log" | grep -v "sensitive to array" | head -20
    FAIL=$((FAIL + 1))
    return
  fi
  timeout 600 vvp "$bin" >"$log" 2>&1
  local rc=$?
  if [ $rc -ne 0 ]; then
    echo "  [FAIL] $name vvp exited rc=$rc (see $log)"
    FAIL=$((FAIL + 1))
    return
  fi
  report "$name" "$log" "$banner"
  grep -E "FAIL|WATCHDOG" "$log" | head -20 || true
}

echo "=============================================================="
echo " Directed cycle-accurate suites"
echo "=============================================================="
run_directed tb_scenarios  tb_scenarios.v TB_SCEN_PASS
run_directed tb_bus_cal    tb_bus_cal.v   TB_BUS_CAL_PASS

echo "=============================================================="
echo " Golden-model cosim (seeds: $SEEDS)"
echo "=============================================================="
if ! iverilog -g2005 -o "$BUILD/tb_cosim" $RTL "$ROOT/tb/tb_cosim.v" \
      >"$LOGD/tb_cosim.compile.log" 2>&1; then
  echo "  [FAIL] tb_cosim compile error"
  grep -v "sensitive to array" "$LOGD/tb_cosim.compile.log" | head -20
  FAIL=$((FAIL + 1))
else
  for s in $SEEDS; do
    echo "== cosim seed $s =="
    cmd="$COSD/vec_s$s.cmd" exp="$COSD/exp_s$s.log" act="$COSD/act_s$s.log"
    if ! "$PY" -I "$ROOT/tools/ref_model.py" gen --seed "$s" \
          --cmd "$cmd" --exp "$exp" >"$LOGD/gen_s$s.log" 2>&1; then
      echo "  [FAIL] ref_model gen seed $s"; cat "$LOGD/gen_s$s.log"
      FAIL=$((FAIL + 1)); continue
    fi
    timeout 600 vvp "$BUILD/tb_cosim" +CMD="$cmd" +OUT="$act" \
          >"$LOGD/cosim_s$s.log" 2>&1
    if ! grep -q "TB_COSIM_DONE" "$LOGD/cosim_s$s.log"; then
      echo "  [FAIL] cosim seed $s did not finish (see $LOGD/cosim_s$s.log)"
      tail -5 "$LOGD/cosim_s$s.log"; FAIL=$((FAIL + 1)); continue
    fi
    if "$PY" -I "$ROOT/tools/ref_model.py" cmp --exp "$exp" --act "$act" \
          >"$LOGD/cmp_s$s.log" 2>&1; then
      printf '  [PASS] cosim seed %-4s %s\n' "$s" "$(grep '^compare' "$LOGD/cmp_s$s.log")"
    else
      echo "  [FAIL] cosim seed $s mismatch (see $LOGD/cmp_s$s.log)"
      head -30 "$LOGD/cmp_s$s.log"; FAIL=$((FAIL + 1))
    fi
  done
fi

echo "=============================================================="
if [ "$FAIL" -eq 0 ]; then
  echo "REGRESSION_PASS: all directed suites and cosim seeds matched"
  echo "Logs under $LOGD"
  exit 0
else
  echo "REGRESSION_FAIL: $FAIL stage(s) failed; logs under $LOGD"
  exit 1
fi
