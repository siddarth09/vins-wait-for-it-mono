#!/usr/bin/env bash
# One-time setup: clone VINS-MONO-ROS2 (ros2_jazzy, pinned commit), apply our patch,
# install our cam2 + IMU configs, build, and create the Python venv.
#   ./setup.sh               full setup (asks for sudo to install apt packages)
#   SKIP_APT=1 ./setup.sh    skip apt + rosdep (packages already installed)
# Re-running is safe. Re-run it after editing anything in config/ to install the change.
set -eo pipefail

PROJ="$(cd "$(dirname "$0")" && pwd)"
WS="$PROJ/ros2_ws"
SRC="$WS/src/VINS-MONO-ROS2"
REPO=https://github.com/dongbo19/VINS-MONO-ROS2.git
BRANCH=ros2_jazzy
COMMIT=b83b9b67980b790c6481e75851c5956c80a63e9a
PATCH="$PROJ/patches/vins-mono-ros2-jazzy.patch"

[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy not found in /opt/ros/jazzy"; exit 1; }
source /opt/ros/jazzy/setup.bash

if [ "${SKIP_APT:-0}" != 1 ]; then
  echo "[setup] system packages (sudo)"
  sudo apt-get update
  sudo apt-get install -y git tmux python3-venv python3-colcon-common-extensions python3-rosdep \
    libceres-dev libgoogle-glog-dev libeigen3-dev libopencv-dev libboost-dev \
    libboost-filesystem-dev libboost-program-options-dev libboost-system-dev \
    ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-tf2-ros ros-jazzy-rviz2 \
    ros-jazzy-rosbag2-storage-default-plugins python3-opencv python3-matplotlib python3-yaml
fi

echo "[setup] VINS-MONO-ROS2 @ ${COMMIT:0:7}"
mkdir -p "$WS/src"
if [ ! -d "$SRC/.git" ]; then
  git clone -b "$BRANCH" "$REPO" "$SRC"
  git -C "$SRC" checkout -q "$COMMIT"
fi
if git -C "$SRC" apply --ignore-whitespace --check "$PATCH" 2>/dev/null; then
  git -C "$SRC" apply --ignore-whitespace --whitespace=nowarn "$PATCH"
  echo "[setup] patch applied"
elif git -C "$SRC" apply --ignore-whitespace --reverse --check "$PATCH" 2>/dev/null; then
  echo "[setup] patch already applied"
else
  echo "[setup] patch does not apply; is $SRC at $COMMIT with no other edits?"; exit 1
fi

echo "[setup] configs: config/cam2_imu -> config_pkg"
mkdir -p "$SRC/config_pkg/config/cam2_imu"
cp "$PROJ"/config/cam2_imu/*.yaml "$SRC/config_pkg/config/cam2_imu/"

if [ "${SKIP_APT:-0}" != 1 ]; then
  echo "[setup] rosdep"
  [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
  rosdep update
  rosdep install --from-paths "$WS/src" --ignore-src -r -y
fi

echo "[setup] colcon build"
(cd "$WS" && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release)

echo "[setup] python venv (rosbags, numpy, pyyaml)"
[ -d "$PROJ/.venv" ] || python3 -m venv "$PROJ/.venv"
"$PROJ/.venv/bin/pip" install -q -r "$PROJ/requirements.txt"

echo "[setup] done. Next: get the data (README section 3) and run ./run_all_tmux.sh"
