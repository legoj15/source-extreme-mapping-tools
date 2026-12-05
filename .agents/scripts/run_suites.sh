#!/usr/bin/env bash
# Run the quick regression suites against the binaries in game/bin/x64 and
# print one pass/fail line per suite. Meant for after a merge or a rebuild.
#
# Usage (from anywhere inside this repository):
#   bash .agents/scripts/run_suites.sh [--only name,name] [--list]
#
# Suites (each passes its own default -game; see AGENTS.md):
#   bspwalk_selftest  bspwalk.exe -selftest
#   bspwalk_fixtures  tests/bspwalk/run_bspwalk_tests.py --walker-args=-vischeck  (about 15 min since the exhaustive confirmation, #196)
#   bspwalk_cache     tests/bspwalk/run_bspwalk_cache_tests.py: -eyeverify on every fixture BSP,
#                     and the same tiers at any eye cache size and thread count (needs the
#                     fixture BSPs bspwalk_fixtures compiles)
#   lmoptimizer       pytest tests/lmoptimizer
#   proplm            pytest tests/proplm
#   vvis_sightline    tests/vvis_sightline/run_sightline_tests.py
#   vvis_mergeflow    tests/vvis_mergeflow/run_mergeflow_tests.py
#
# Opt-in suites (not in the default run: they need the SDK reference binaries and the SDK game dir, and
# take screenshots through hl2.exe when the results differ; ask for them with --only):
#   compare_vrad      tests/compare/run_compare_tests.ps1 -Tool vrad -Group core
#   compare_vvis      tests/compare/run_compare_tests.ps1 -Tool vvis -Group core
# Other groups (props, supersampling, production) and the timeout options: run the script directly.
#
# Not run here (slow): run_bspwalk_tests.py --regen.
# Logs: game/bin/x64/tests/out/logs/<timestamp>_suites/<suite>.log
# Exit code: 0 when every selected suite passed, 1 otherwise.
set -uo pipefail

root=$(git rev-parse --show-toplevel)
x64="$root/game/bin/x64"
ut="$x64/tests"
all="bspwalk_selftest bspwalk_fixtures bspwalk_cache lmoptimizer proplm vvis_sightline vvis_mergeflow"
optin="compare_vrad compare_vvis"
only=$all

while [ "$#" -gt 0 ]; do
  case "$1" in
    --only) only=$(echo "$2" | tr ',' ' '); shift 2 ;;
    --list) echo "$all" | tr ' ' '\n'; echo "opt-in (name them with --only): $optin" >&2; exit 0 ;;
    *) sed -n '2,27p' "$0" >&2; exit 2 ;;
  esac
done

logdir="$ut/out/logs/$(date +%Y%m%d_%H%M%S)_suites"
mkdir -p "$logdir"

run_suite() {
  case "$1" in
    bspwalk_selftest) (cd "$x64" && ./bspwalk.exe -selftest) ;;
    bspwalk_fixtures) python "$ut/bspwalk/run_bspwalk_tests.py" --walker-args=-vischeck ;;
    bspwalk_cache)    python -I "$ut/bspwalk/run_bspwalk_cache_tests.py" ;;
    lmoptimizer)      python -m pytest "$ut/lmoptimizer" -q -o cache_dir="$ut/out/.pytest_cache" ;;
    proplm)           python -m pytest "$ut/proplm" -q -o cache_dir="$ut/out/.pytest_cache" ;;
    vvis_sightline)   python -I "$ut/vvis_sightline/run_sightline_tests.py" ;;
    vvis_mergeflow)   python -I "$ut/vvis_mergeflow/run_mergeflow_tests.py" ;;
    compare_vrad)     pwsh -NoProfile -File "$ut/compare/run_compare_tests.ps1" -Tool vrad -Group core ;;
    compare_vvis)     pwsh -NoProfile -File "$ut/compare/run_compare_tests.ps1" -Tool vvis -Group core ;;
    *) echo "unknown suite $1"; return 2 ;;
  esac
}

failed=0
summary=""
for s in $only; do
  start=$(date +%s)
  run_suite "$s" > "$logdir/$s.log" 2>&1
  rc=$?
  secs=$(( $(date +%s) - start ))
  if [ "$rc" -eq 0 ]; then verdict=PASS; else verdict=FAIL; failed=1; fi
  line=$(printf '%-17s %s  rc=%d  %4ds  %s' "$s" "$verdict" "$rc" "$secs" "$(grep -v '^[[:space:]]*$' "$logdir/$s.log" | tail -1 | cut -c1-110)")
  echo "$line"
  summary="$summary$line"$'\n'
done
printf '%s' "$summary" > "$logdir/summary.txt"
echo "logs: $logdir"
exit $failed
