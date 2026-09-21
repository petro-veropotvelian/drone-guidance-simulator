#!/usr/bin/env bash
set -euo pipefail

# ============================================================================
# run_courseproject_tests.sh — Course project Stage 5 automation.
#
# Runs the compiled simulator locally for every combination of
#   15 scenarios (T01..T15)  x  5 initial-condition variants  x  2 algorithms
# = 150 runs, packages the results per (algorithm, variant) into a
# batch.json matching cppmiltech.com.ua's course-work batch-checker format
# ({"T01": {...}, "T02": {...}, ...}), POSTs each of the 10 batches to the
# checker, and prints a summary table across all ten.
#
# EDIT BEFORE RUNNING:
#   - VARIANT_* arrays below (currently placeholder numbers - fill in your
#     own 5 starting positions/directions).
#   - ENHANCED_ARGS if you want different --pursuit-iterations etc.
#   - BIN / SCENARIOS_DIR if your paths differ from the defaults.
#
# Usage:
#   BIN=./build/drone_simulatorCP SCENARIOS_DIR=./cw_scenarios \
#     ./run_courseproject_tests.sh
# ============================================================================

BIN="${BIN:-./drone_simulatorCP}"
SCENARIOS_DIR="${SCENARIOS_DIR:-./scenarios}"          # must contain T01..T15/{config,targets,ammo}.json + ballistic_table.txt
OUT_DIR="${OUT_DIR:-./cw_run_results}"
CHECKER_URL="http://cppmiltech.com.ua/hw3/api/cw/check-batch"

mkdir -p "$OUT_DIR"

# ---- Initial-condition variants: REPLACE these five with your own cases --
# Each variant overrides ONLY drone.position.{x,y} and drone.initialDirection
# in a COPY of each test's own official config.json - everything else
# (hitRadius, attackSpeed, accelerationPath, ammo, ...) stays exactly as
# downloaded from the "Тести курсової" table, since the checker validates
# against ITS OWN copy of those values.
# "orig" for X/Y/DIR means: keep that test's own official value unchanged
# (see apply_variant() below) - use it for a baseline variant that reflects
# the exact starting conditions each test ships with.
VARIANT_IDS=(V0_orig V1  V2   V3   V4)
VARIANT_X=(orig      50   250  150   300)
VARIANT_Y=(orig      300  50   400   100)
VARIANT_DIR=(orig    1.57 3.14 -1.57 0.78)

ALGOS=(basic enhanced)
ENHANCED_ARGS="--pursuit-iterations 10 --validation-window 5 --validation-tol 0.5 --max-validation-attempts 3"

TESTS=(T01 T02 T03 T04 T05 T06 T07 T08 T09 T10 T11 T12 T13 T14 T15)

apply_variant() {
   # $1=src config.json  $2=dst config.json  $3=x  $4=y  $5=initialDirection
   # "orig" for any of x/y/d leaves that field exactly as the official
   # config.json already has it - use this for a baseline variant.
   python3 - "$1" "$2" "$3" "$4" "$5" << 'PYEOF'
import json, sys
src, dst, x, y, d = sys.argv[1:6]
cfg = json.load(open(src))
if x != "orig":
   cfg["drone"]["position"]["x"] = float(x)
if y != "orig":
   cfg["drone"]["position"]["y"] = float(y)
if d != "orig":
   cfg["drone"]["initialDirection"] = float(d)
json.dump(cfg, open(dst, "w"))
PYEOF
}

for algo in "${ALGOS[@]}"; do
   for v_idx in "${!VARIANT_IDS[@]}"; do
      vid="${VARIANT_IDS[$v_idx]}"
      batch_tmp="$OUT_DIR/batch_${algo}_${vid}.json.tmp"
      batch_file="$OUT_DIR/batch_${algo}_${vid}.json"
      echo "{" > "$batch_tmp"
      first=1

      for t in "${TESTS[@]}"; do
         run_dir="$OUT_DIR/run_${algo}_${vid}_${t}"
         mkdir -p "$run_dir"
         apply_variant "$SCENARIOS_DIR/$t/config.json" "$run_dir/config.json" \
            "${VARIANT_X[$v_idx]}" "${VARIANT_Y[$v_idx]}" "${VARIANT_DIR[$v_idx]}"
         cp "$SCENARIOS_DIR/$t/targets.json" "$SCENARIOS_DIR/$t/ammo.json" \
            "$SCENARIOS_DIR/$t/ballistic_table.txt" "$run_dir/"

         (
            cd "$run_dir"
            if [ "$algo" = "enhanced" ]; then
               # shellcheck disable=SC2086
               "$BIN" --algorithm enhanced $ENHANCED_ARGS > run.log 2>&1 || true
            else
               "$BIN" --algorithm basic > run.log 2>&1 || true
            fi
         )

         if [ ! -f "$run_dir/simulation.json" ]; then
            echo "  [WARN] $algo/$vid/$t: simulation.json missing (crash?) - see $run_dir/run.log" >&2
            continue
         fi

         [ "$first" -eq 0 ] && echo "," >> "$batch_tmp"
         first=0
         # simulation.json is already {totalSteps, pathEfficiency, steps:[...]}
         # - exactly the three fields the batch format wants per test id.
         printf '"%s": ' "$t" >> "$batch_tmp"
         cat "$run_dir/simulation.json" >> "$batch_tmp"
      done
      echo "}" >> "$batch_tmp"
      python3 -c "import json; json.dump(json.load(open('$batch_tmp')), open('$batch_file','w'))"
      rm -f "$batch_tmp"
      echo "Built $batch_file"

      resp_file="$OUT_DIR/response_${algo}_${vid}.json"
      curl -sS -X POST "$CHECKER_URL" \
           -H 'Content-Type: application/json' \
           --data @"$batch_file" -o "$resp_file"
      echo "  -> checker response saved to $resp_file"
   done
done

echo
echo "=== Summary across all (algorithm, variant) combinations ==="
OUT_DIR="$OUT_DIR" python3 << 'PYEOF'
import json, glob, os
out_dir = os.environ["OUT_DIR"]
print(f"{'algo':10s} {'variant':8s}  summary")
for f in sorted(glob.glob(os.path.join(out_dir, "response_*.json"))):
    name = os.path.basename(f)[len("response_"):-len(".json")]
    algo, vid = name.rsplit("_", 1)
    d = json.load(open(f))
    print(f"{algo:10s} {vid:8s}  {d.get('summary', d)}")
PYEOF
