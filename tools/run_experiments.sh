#!/usr/bin/env bash
# Run VINS-Mono repeatedly on the merged bag, headless, and archive each run in results/exp/<name>_r<i>/.
#   tools/run_experiments.sh                 # the default experiment list below
# Each entry: name config rate runs
set -u
PROJ="$(cd "$(dirname "$0")/.." && pwd)"; cd "$PROJ"
BAG="${BAG:-$PROJ/bags_merged/all_bags}"   # override: BAG=/path/to/all_bags tools/run_experiments.sh
EXPS=(
  "E1_baseline   cam2_imu/cam2_imu_config.yaml 1.0 3"
  "E2_tuned      cam2_imu/cam2_imu_loop.yaml   1.0 3"
  "E3_tuned_half cam2_imu/cam2_imu_loop.yaml   0.5 2"
)
mkdir -p results/exp
for e in "${EXPS[@]}"; do
  read -r NAME CFG RATE N <<<"$e"
  for i in $(seq "$N"); do
    OUTD="results/exp/${NAME}_r$i"
    [ -f "$OUTD/summary.txt" ] && { echo "skip $OUTD (done)"; continue; }
    echo "=== $(date +%T) $NAME run $i/$N (config $CFG, rate $RATE)"
    rm -rf results/sequential
    SESSION=vinsexp HEADLESS=1 CONFIG="$CFG" RATE="$RATE" ./run_all_tmux.sh "$BAG" </dev/null >/dev/null
    for _ in $(seq 900); do [ -f results/sequential/summary.txt ] && break; sleep 1; done
    sleep 2
    tmux kill-session -t vinsexp 2>/dev/null
    if [ -f results/sequential/summary.txt ]; then
      rm -rf "$OUTD"; mv results/sequential "$OUTD"; echo "    -> $OUTD"; sed -n 2,4p "$OUTD/summary.txt"
    else
      echo "    TIMEOUT, see results/sequential"; ./run_all_tmux.sh --kill >/dev/null 2>&1; mv results/sequential "$OUTD.failed" 2>/dev/null
    fi
  done
done
echo "=== $(date +%T) all done"
