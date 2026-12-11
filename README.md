# VINS-Mono on ROS 2 Jazzy: EECE5554 Project

Monocular visual-inertial odometry with [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) on a
NUFR-M3F indoor recording, using camera **cam2** and the **`/imu/imu_compensated`** IMU, on
**Ubuntu 24.04 + ROS 2 Jazzy**.

**Deliverables:** [final report (PDF)](Team4_VINS_MONO.pdf) ·
[final presentation (PDF)](VINS-Mono%20Final%20Project%20presentation.pdf) ·
[merged-bag baseline experiment](results/2026-12-09-merged-bag-baseline/)

## Quick start

Prerequisites: Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
installed (`ros-jazzy-desktop`).

```bash
git clone git@github.com:siddarth09/vins-wait-for-it-mono.git ~/eece5554_proj
cd ~/eece5554_proj
./setup.sh                      # apt packages, VINS clone + patch, our configs, build, Python venv (~1 min build)

# Data: download the merged bag folder (link in section 3) to bags_merged/all_bags/
CONFIG=cam2_imu/cam2_imu_loop.yaml ./run_all_tmux.sh bags_merged/all_bags
```

The last command opens a tmux session with RViz and plays the whole recording. When it ends, the
summary is printed and everything is saved in `results/sequential/`.

## 1. What's in this repo

| Path | Contents |
|---|---|
| `setup.sh` | One-command setup. Re-run it after editing anything in `config/`. `SKIP_APT=1 ./setup.sh` skips apt and rosdep. |
| `patches/vins-mono-ros2-jazzy.patch` | Our changes to the VINS port (see below) |
| `config/cam2_imu/` | VINS configs for cam2 + IMU: `cam2_imu_config.yaml` (baseline), `cam2_imu_loop.yaml` (tuned) |
| `run_all_tmux.sh` | Runs VINS on one or more bags in tmux and summarizes the result |
| `convert_bags.sh` | Converts the original ROS 1 bags to ROS 2 (only needed without the merged bag) |
| `tools/` | `traj_summary.py`, `split_by_bag.py` (used by `run_all_tmux.sh`); `run_experiments.sh`, `report_figures.py` (report experiments); `run_experiment.py`, `analyze_run.py`, `input_quality.py` (baseline experiment, section 7) |
| `results/2026-12-09-merged-bag-baseline/` | Recorded baseline run: CSVs, logs, plot, report |

**VINS source.** The original VINS-Mono is ROS 1 only. `setup.sh` clones the community ROS 2 port
[dongbo19/VINS-MONO-ROS2](https://github.com/dongbo19/VINS-MONO-ROS2), branch `ros2_jazzy`, pinned to commit
`b83b9b67980b790c6481e75851c5956c80a63e9a`, into `ros2_ws/`, and applies our patch:

| Change | Why |
|---|---|
| `ceres::LocalParameterization` → `ceres::Manifold` | Ubuntu 24.04 ships Ceres 2.2, which removed `LocalParameterization`. The math is unchanged. |
| Nanosecond timestamps in `vins_result_no_loop.csv` | The port wrote whole seconds only. |
| `config:=` launch argument | Selects our config without editing launch files. |

## 2. Configs

Both configs use our Kalibr calibration of cam2 + IMU (pinhole-radtan intrinsics, camera→IMU extrinsics =
inverse of Kalibr `T_cam_imu`, time offset `td` = 10.9 ms refined online, Kalibr IMU noise × 10). They differ in:

| Parameter | Baseline | Tuned | Why |
|---|---|---|---|
| `freq` | 10 Hz | 20 Hz | cam2 is 20 Hz; the baseline uses every other frame |
| `max_cnt` / `min_dist` | 150 / 30 px | 200 / 25 px | More features, more matches for loop verification |
| `equalize` | 0 | 1 | Histogram equalization (CLAHE) |
| `keyframe_parallax` | 10 px | 8 px | More keyframes, more loop candidates |
| `fast_relocalization` | 0 | 1 | Accepted loops also correct the live estimator |

After editing a config, run `SKIP_APT=1 ./setup.sh` to install it (launch files read from `ros2_ws/install/`).

## 3. Data

**Merged bag (recommended).** Download the whole
[`all_bags` folder](https://drive.google.com/drive/folders/1r3Xa_wXCNvud80VFpjIQeHTXx6BkdPDO) to
`bags_merged/all_bags/`, keeping `all_bags.db3` and `metadata.yaml` together. It is one 112.5 s ROS 2 bag
(2.46 GiB) with 2250 cam2 images (20 Hz, 720 × 540) and 22 507 IMU messages (200 Hz).

**Original ROS 1 bags (optional).** The merged bag combines four consecutive recordings: each starts one
sample after the previous one ends.

| Bag | Duration | Size |
|---|---|---|
| `2023-03-14-12-12-59_31b.bag` | 17 s | 5.7 GB |
| `2023-03-14-12-13-30_32.bag` | 32 s | 10.7 GB |
| `2023-03-14-12-14-02_33.bag` | 32 s | 10.7 GB |
| `2023-03-14-12-14-34_34.bag` | 32 s | 10.7 GB |

If you have them, put them in `bags/` and run `./convert_bags.sh`. It writes ROS 2 bags with only cam2 + IMU to
`bags_ros2/` (380–710 MB each) and skips bags that are already converted. `TOPICS=all ./convert_bags.sh` keeps
every topic.

## 4. Run

```bash
CONFIG=cam2_imu/cam2_imu_loop.yaml ./run_all_tmux.sh bags_merged/all_bags
```

The script starts the feature tracker (+ RViz2) and estimator + pose graph once, plays the bags given (or,
with no arguments, converts and plays every bag in `bags_ros2/` back to back), then stops the nodes and writes
`results/sequential/`. tmux windows: `control` (progress, summary), `tracker`, `estimator`, `bag`. Switch with
`Ctrl-b n`/`p` or the mouse, detach with `Ctrl-b d`, re-attach with `tmux attach -t vins`.

| Option | Effect |
|---|---|
| `CONFIG=cam2_imu/cam2_imu_config.yaml` | Config to use (default: baseline) |
| `RATE=0.5` | Playback rate (default 1.0) |
| `HEADLESS=1` | No RViz |
| `RESTART=1` | Restart the nodes for every bag; results in `results/<bag>/` |
| `SESSION=name` | tmux session name (default `vins`) |
| `./run_all_tmux.sh --kill` | Stop the session and leftover nodes |

Each run overwrites `results/sequential/`; copy it first to keep it.

**By hand (three terminals),** after `source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash`:

```bash
ros2 launch feature_tracker vins_feature_tracker.launch.py config:=cam2_imu/cam2_imu_loop.yaml   # + RViz2
ros2 launch vins_estimator euroc.launch.py config:=cam2_imu/cam2_imu_loop.yaml                   # + pose graph
ros2 bag play bags_merged/all_bags
```

Useful RViz topics: `/feature_tracker/feature_img` (tracked features), `/vins_estimator/path` (VIO),
`/pose_graph/pose_graph_path` (after loop closure), `/pose_graph/match_image` (loop candidates).

## 5. Outputs

| File in `results/sequential/` | Contents |
|---|---|
| `vins_result_no_loop.csv` | VIO poses: `t_ns, x, y, z, qw, qx, qy, qz, vx, vy, vz` |
| `vins_result_loop.csv` | Pose-graph keyframes: `t_ns, x, y, z, qw, qx, qy, qz`. Present even without an accepted loop. |
| `estimator.log`, `feature_tracker.log`, `bag_play_*.log`, `config_used.yaml` | Logs and the exact config |
| `summary.txt` | Initializations, crashes, and per-trajectory path length, start→end, largest step |

Poses are in VINS's gravity-aligned world frame, with the origin at the first pose. There is no ground truth, so
the summary measures plausibility, not accuracy. At 10–20 poses/s, a step over 1 m means tracking was lost. To
check for loop closures: `grep -c "detect loop" results/sequential/estimator.log`.

## 6. Results

From the [final report](Team4_VINS_MONO.pdf): 8 headless runs on the merged bag on a 24-thread desktop,
reproducible with `tools/run_experiments.sh` (results in `results/exp/`) and `tools/report_figures.py` (figures).

| Experiment | Runs | Jumps > 1 m per run | Path length | Resets | Loops |
|---|---|---|---|---|---|
| E1 baseline, 1.0× | 3 | 4, 4, 12 | 104, 104, 283 m | 0, 0, 1 | 0 |
| E2 tuned, 1.0× | 3 | 6, 6, 4 | 161, 161, 131 m | 0 | 0 |
| E3 tuned, 0.5× | 2 | 2, 2 | 111, 111 m | 0 | 0 |

- Every run initialized within 0.9–1.6 s and none crashed during playback.
- All jumps fall between 41 s and 70 s (pieces `_32`/`_33`, a long curved corridor). `_31b` and `_34` tracked
  cleanly in every run.
- Results are not fully repeatable: in E1 and E2, two runs were byte-identical and the third diverged.
- The tuned config helped only at half speed. The estimator does not fully keep up in real time at 20 Hz.
- **Loop closure never fired, and can't on this data:** an image-matching check shows cam2 never sees the same
  scene twice, although the heading turns through a full circle (−362°).

## 7. Merged-bag baseline experiment (2026-12-09)

A separate single baseline run on ARM64 Ubuntu 24.04 with 2 CPU cores and 3 GiB RAM, recorded with
`tools/run_experiment.py`. [Report (PDF)](results/2026-12-09-merged-bag-baseline/report.pdf) ·
[summary](results/2026-12-09-merged-bag-baseline/summary.json) ·
[logs and outputs](results/2026-12-09-merged-bag-baseline/)

- Playback completed: 1,112 VIO poses from 1.33 s to 112.43 s, path 109.38 m.
- Four adjacent steps over 1 m (43.13, 43.23, 60.33 and 65.13 s), consistent with E1 above. No reset or crash
  during playback, and no verified loop closure.
- At shutdown the nodes did not stop cleanly (`vins_estimator` and `pose_graph` SIGABRT, `feature_tracker`
  needed SIGKILL). This happened after playback, not during it.

![Estimated VIO trajectory and pose-graph keyframes. No ground truth is plotted.](results/2026-12-09-merged-bag-baseline/trajectory.png)

To reproduce, after `setup.sh` (on machines with little memory, build with
`MAKEFLAGS=-j1 colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release` in `ros2_ws/`):

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
python3 tools/run_experiment.py --bag "$PWD/bags_merged/all_bags" --out results/local-runs/smoke-001 --duration 5
python3 tools/run_experiment.py --bag "$PWD/bags_merged/all_bags" --out results/local-runs/full-001
```

Use a fresh `--out` directory for every run.

## 8. Known issues

- **VINS-Mono can't run camera-only:** initialization and optimization need the IMU.
- **Nodes don't shut down cleanly** (SIGABRT on Ctrl-C). Harmless for the results, which are written during the run.
- **`setup.sh` says the patch does not apply:** `ros2_ws/src/VINS-MONO-ROS2` has other edits or is at another
  commit. Delete `ros2_ws/` and run `setup.sh` again.
- **Ceres errors about `local_parameterization.h`:** the patch wasn't applied.
- **pixi / RoboStack:** the workspace builds in a pixi environment (with GCC 13, Boost 1.86 and `-DGLOG_USE_GLOG_EXPORT`),
  but it can only use OpenCV 4.11, and on our data that gave very different trajectories (≈840 m path instead of
  ≈104 m). All results here use the apt setup above.
