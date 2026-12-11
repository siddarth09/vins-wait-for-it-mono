#!/usr/bin/env bash
# Run VINS-Mono on ALL bags in a tmux session.
#
# Default (sequential): the nodes start ONCE, then every bag in bags_ros2/ is played back to back
# (filename order = time order) without stopping the nodes -> one continuous trajectory, split per bag
# at the end. Any new bags/*.bag are converted to bags_ros2/ first.
#
#   ./run_all_tmux.sh                 # sequential, nodes stay up across bags (default)
#   RESTART=1 ./run_all_tmux.sh       # each bag on its own: nodes restarted for every bag
#   ./run_all_tmux.sh bags_ros2/X ... # only these ROS 2 bags (in the given order)
#   RATE=0.5 ./run_all_tmux.sh        # slower bag playback (default 1.0)
#   HEADLESS=1 ./run_all_tmux.sh      # no RViz
#   ./run_all_tmux.sh --kill          # stop everything
#
# tmux session "vins":
#   window "control"   : progress + final summary (this is where you land)
#   window "tracker"   : feature tracker (+ RViz2)
#   window "estimator" : vins_estimator + pose_graph
#   window "bag"       : ros2 bag play (re-created for each bag)
# Switch windows: Ctrl-b then n / p (or click, mouse is on). Detach: Ctrl-b d.
#
# Results:
#   sequential -> results/sequential/   full CSVs + logs, per-bag CSVs + summary.txt
#   RESTART=1  -> results/<bag>/        CSVs, logs, summary.txt per bag
set -o pipefail

PROJ="$(cd "$(dirname "$0")" && pwd)"
SELF="$PROJ/$(basename "$0")"
SESSION="${SESSION:-vins}"
CONFIG="${CONFIG:-cam2_imu/cam2_imu_config.yaml}"   # relative to config_pkg/config
RATE="${RATE:-1.0}"
HEADLESS="${HEADLESS:-0}"
RESTART="${RESTART:-0}"
STARTUP_WAIT="${STARTUP_WAIT:-6}"   # seconds to let the nodes come up before the first bag
NODE_RE="$PROJ/ros2_ws/install/(feature_tracker|vins_estimator|pose_graph)/"

ros_env() {
  source /opt/ros/jazzy/setup.bash
  source "$PROJ/ros2_ws/install/setup.bash"
  SHARE="$(ros2 pkg prefix config_pkg)/share/config_pkg"
  CFG_FILE="$SHARE/config/$CONFIG"
  OUT="$(sed -n 's/^output_path:[[:space:]]*"\([^"]*\)".*/\1/p' "$CFG_FILE")"
}
# tmux windows get tmux's environment, not ours: pass the settings explicitly
win() { local name="$1"; shift
  tmux new-window -d -t "$SESSION" -n "$name" \
    "SESSION='$SESSION' CONFIG='$CONFIG' RATE='$RATE' HEADLESS='$HEADLESS' '$SELF' $*"; }
nodes_alive()     { pgrep -f "$NODE_RE" >/dev/null; }
estimator_alive() { pgrep -f "$PROJ/ros2_ws/install/vins_estimator/" >/dev/null; }
kill_nodes()      { pkill -INT -f "$NODE_RE"; sleep 3; pkill -KILL -f "$NODE_RE" 2>/dev/null; }

case "$1" in
  # ---------------- per-window commands (run inside tmux) ----------------
  --tracker)
    ros_env; RES="$2"
    if [ "$HEADLESS" = 1 ]; then
      ros2 run feature_tracker feature_tracker --ros-args \
        -r __ns:=/feature_tracker -r __node:=feature_tracker \
        -p config_file:="$CFG_FILE" -p vins_folder:="$SHARE/config/../" 2>&1 | tee "$RES/feature_tracker.log"
    else
      ros2 launch feature_tracker vins_feature_tracker.launch.py config:="$CONFIG" 2>&1 | tee "$RES/feature_tracker.log"
    fi
    exit ;;
  --estimator)
    ros_env; RES="$2"
    ros2 launch vins_estimator euroc.launch.py config:="$CONFIG" 2>&1 | tee "$RES/estimator.log"
    exit ;;
  --play)
    ros_env; BAG="$2"; LOG="$3"
    echo "playing $(basename "$BAG") at rate $RATE"
    ros2 bag play "$BAG" --rate "$RATE" 2>&1 | tee "$LOG"
    tmux wait-for -S "$SESSION-bag-done"
    exit ;;
  --kill)
    tmux kill-session -t "$SESSION" 2>/dev/null && echo "killed tmux session $SESSION"
    kill_nodes; exit 0 ;;

  # ---------------- the loop (runs in the "control" window) ----------------
  --loop)
    shift
    ros_env

    start_nodes() {   # $1 = results dir for the node logs
      nodes_alive && { echo "  leftover VINS nodes found, stopping them"; kill_nodes; }
      mkdir -p "$OUT"; rm -f "$OUT"/vins_result_*.csv
      win tracker   --tracker "'$1'"
      win estimator --estimator "'$1'"
      echo "  nodes starting, waiting ${STARTUP_WAIT}s"; sleep "$STARTUP_WAIT"
    }
    play_bag() {      # $1 = bag dir, $2 = play log
      win bag --play "'$1'" "'$2'"
      tmux wait-for "$SESSION-bag-done"
      tmux kill-window -t "$SESSION:bag" 2>/dev/null
    }
    stop_nodes() {    # $1 = results dir
      sleep 3   # let the estimator finish the last frames
      echo "  stopping nodes"
      for w in tracker estimator; do tmux send-keys -t "$SESSION:$w" C-c 2>/dev/null; done
      for _ in $(seq 10); do nodes_alive || break; sleep 1; done
      nodes_alive && pkill -KILL -f "$NODE_RE"
      for w in tracker estimator bag; do tmux kill-window -t "$SESSION:$w" 2>/dev/null; done
      cp "$OUT"/vins_result_*.csv "$1"/ 2>/dev/null
      cp "$CFG_FILE" "$1/config_used.yaml"
    }
    health() {        # $1 = results dir
      grep -q "Initialization finish" "$1/estimator.log" \
        && echo "initialized: yes ($(grep -c 'Initialization finish' "$1/estimator.log")x)" || echo "initialized: NO"
      grep -q "process has died" "$1/estimator.log" "$1/feature_tracker.log" \
        && echo "crash: YES ($(grep -ho 'process has died \[pid [0-9]*, exit code [-0-9]*' "$1"/*.log | head -1))" || echo "crash: no"
      grep -q "image discontinue" "$1/feature_tracker.log" \
        && echo "warning: image discontinue x$(grep -c 'image discontinue' "$1/feature_tracker.log") (tracker reset)"
    }

    if [ $# -gt 0 ]; then
      BAGS=("$@")
    else
      echo "=== converting any new ROS 1 bags in bags/ ==="
      "$PROJ/convert_bags.sh" || { echo "bag conversion failed"; read -r -p "Enter to exit"; exit 1; }
      BAGS=("$PROJ"/bags_ros2/*/)
    fi
    BAGS=("${BAGS[@]%/}")
    MODE=sequential; [ "$RESTART" = 1 ] && MODE="restart per bag"
    echo; echo "=== ${#BAGS[@]} bag(s), mode: $MODE, config $CONFIG, rate $RATE, headless=$HEADLESS ==="
    printf '  %s\n' "${BAGS[@]##*/}"

    if [ "$RESTART" != 1 ]; then
      # ---- sequential: nodes stay up for all bags ----
      RES="$PROJ/results/sequential"
      rm -rf "$RES"; mkdir -p "$RES"
      echo; start_nodes "$RES"
      i=0
      for BAG in "${BAGS[@]}"; do
        i=$((i+1)); NAME="$(basename "$BAG")"
        [ -f "$BAG/metadata.yaml" ] || { echo "[$i/${#BAGS[@]}] $NAME: not a ROS 2 bag, skipping"; continue; }
        if ! estimator_alive; then echo "[$i/${#BAGS[@]}] vins_estimator is not running any more, stopping here"; break; fi
        echo "[$i/${#BAGS[@]}] playing $NAME"
        play_bag "$BAG" "$RES/bag_play_$NAME.log"
      done
      stop_nodes "$RES"
      {
        echo "mode: sequential (nodes kept running)   config: $CONFIG   rate: $RATE"
        health "$RES"
        echo; echo "whole run:"
        "$PROJ/.venv/bin/python" -I "$PROJ/tools/traj_summary.py" "$RES/vins_result_no_loop.csv" "$RES/vins_result_loop.csv"
        echo; echo "per bag (VIO, no loop):"
        "$PROJ/.venv/bin/python" -I "$PROJ/tools/split_by_bag.py" "$RES/vins_result_no_loop.csv" "${BAGS[@]}"
      } > "$RES/summary.txt" 2>&1
      echo; echo "================ SUMMARY ================"
      cat "$RES/summary.txt"
      echo; echo "results in $RES/"
    else
      # ---- restart per bag ----
      i=0
      for BAG in "${BAGS[@]}"; do
        i=$((i+1)); NAME="$(basename "$BAG")"; RES="$PROJ/results/$NAME"
        echo; echo "=== [$i/${#BAGS[@]}] $NAME ==="
        [ -f "$BAG/metadata.yaml" ] || { echo "  not a ROS 2 bag, skipping"; continue; }
        rm -rf "$RES"; mkdir -p "$RES"
        start_nodes "$RES"
        echo "  playing bag"
        play_bag "$BAG" "$RES/bag_play.log"
        stop_nodes "$RES"
        { echo "bag: $NAME   config: $CONFIG   rate: $RATE"; health "$RES"
          "$PROJ/.venv/bin/python" -I "$PROJ/tools/traj_summary.py" "$RES/vins_result_no_loop.csv" "$RES/vins_result_loop.csv"
        } > "$RES/summary.txt" 2>&1
        sed 's/^/  /' "$RES/summary.txt"
      done
      echo; echo "================ SUMMARY ================"
      for BAG in "${BAGS[@]}"; do
        S="$PROJ/results/$(basename "$BAG")/summary.txt"; [ -f "$S" ] && { echo; cat "$S"; }
      done
      echo; echo "results in $PROJ/results/<bag>/"
    fi
    echo "(Ctrl-b d to detach, or exit this shell to close the session)"
    exec bash ;;
esac

# ---------------- entry point: create the session and attach ----------------
command -v tmux >/dev/null || { echo "tmux not installed: sudo apt install tmux"; exit 1; }
[ -f "$PROJ/ros2_ws/install/setup.bash" ] || { echo "workspace not built: $PROJ/ros2_ws/install missing"; exit 1; }
if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "tmux session '$SESSION' already exists. Attach: tmux attach -t $SESSION   or stop it: $0 --kill"
  exit 1
fi
ARGS=""; for a in "$@"; do ARGS+=" '$(realpath "$a")'"; done
tmux new-session -d -s "$SESSION" -n control \
  "SESSION='$SESSION' CONFIG='$CONFIG' RATE='$RATE' HEADLESS='$HEADLESS' RESTART='$RESTART' STARTUP_WAIT='$STARTUP_WAIT' '$SELF' --loop$ARGS"
tmux set-option -t "$SESSION" mouse on >/dev/null
if [ -n "$TMUX" ]; then
  tmux switch-client -t "$SESSION"
elif [ -t 1 ]; then
  tmux attach -t "$SESSION"
else
  echo "started tmux session '$SESSION' (attach with: tmux attach -t $SESSION)"
fi
