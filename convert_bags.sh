#!/usr/bin/env bash
# Convert ROS 1 bags in bags/ to ROS 2 bags in bags_ros2/, keeping only the
# topics VINS-Mono needs (cam2 + IMU) so the output is small.
#   ./convert_bags.sh                      # all bags/*.bag
#   ./convert_bags.sh bags/foo.bag ...     # specific bags
#   TOPICS="/camera_array/cam0/image_raw /imu/imu_compensated" ./convert_bags.sh
#   TOPICS=all ./convert_bags.sh           # keep every topic
set -eo pipefail

PROJ="$(cd "$(dirname "$0")" && pwd)"
TOPICS="${TOPICS:-/camera_array/cam2/image_raw /imu/imu_compensated}"
DST="$PROJ/bags_ros2"
mkdir -p "$DST"

[ $# -gt 0 ] && BAGS=("$@") || BAGS=("$PROJ"/bags/*.bag)
for b in "${BAGS[@]}"; do
  out="$DST/$(basename "$b" .bag)"
  if [ -d "$out" ]; then echo "[convert] skip (exists): $out"; continue; fi
  echo "[convert] $b -> $out"
  if [ "$TOPICS" = all ]; then
    "$PROJ/.venv/bin/rosbags-convert" --src "$b" --dst "$out"
  else
    # shellcheck disable=SC2086
    "$PROJ/.venv/bin/rosbags-convert" --src "$b" --dst "$out" --include-topic $TOPICS
  fi
done
