# VINS-Mono on ROS 2 Jazzy: EECE5554 Project

Monocular visual-inertial odometry with **VINS-Mono** on our recorded ROS 1 bags, using
**camera_array cam2** and the **`/imu/imu_compensated`** IMU, on **Ubuntu 24.04 + ROS 2 Jazzy**.

This README is the complete setup guide. You only need it and the bag files. Copy the blocks in order.
The repository also holds our final deliverables and recorded experiment artifacts:

- [Final report (PDF)](Team4_VINS_MONO.pdf) · [Final presentation (PDF)](VINS-Mono%20Final%20Project%20presentation.pdf)
- [Merged-bag baseline experiment (2026-12-09)](#11-merged-bag-baseline-experiment-2026-12-09)
 · [its report (PDF)](results/2026-12-09-merged-bag-baseline/report.pdf)
 · [recorded outputs and logs](results/2026-12-09-merged-bag-baseline/)

## Contents
1. [Which VINS-Mono repo](#1-which-vins-mono-repo)
2. [Prerequisites](#2-prerequisites)
3. [Clone, patch and build](#3-clone-patch-and-build)
4. [Add our cam2 + IMU configs](#4-add-our-cam2--imu-configs)
5. [Add the helper scripts](#5-add-the-helper-scripts)
6. [Get and convert the bags](#6-get-and-convert-the-bags)
7. [Run VINS-Mono](#7-run-vins-mono): one bag by hand, or all bags with one command
8. [Outputs and the summary](#8-outputs-and-the-summary)
9. [Calibration details](#9-calibration-details)
10. [Results so far and known issues](#10-results-so-far-and-known-issues)
11. [Merged-bag baseline experiment (2026-12-09)](#11-merged-bag-baseline-experiment-2026-12-09)

---

## 1. Which VINS-Mono repo

The original [HKUST-Aerial-Robotics/VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) is ROS 1
only. Use this community ROS 2 port:

| | |
|---|---|
| Repo | https://github.com/dongbo19/VINS-MONO-ROS2 |
| Branch | `ros2_jazzy` |
| Commit | `b83b9b67980b790c6481e75851c5956c80a63e9a` (use exactly this one) |

**It does not build on Ubuntu 24.04 as-is.** Step 3 applies a small patch with these changes:

| Change | Why |
|---|---|
| `ceres::LocalParameterization` → `ceres::Manifold` (camera_model, vins_estimator, pose_graph) | Ubuntu 24.04 ships Ceres 2.2, which removed `LocalParameterization`. The math is unchanged. |
| Timestamp fix in `vins_result_no_loop.csv` | The port wrote whole seconds only; it now writes nanoseconds like upstream VINS-Mono. |
| `config:=` launch argument for both launch files | Lets us choose our config without editing launch files. |

---

## 2. Prerequisites

- Ubuntu 24.04
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) (`ros-jazzy-desktop`, which includes RViz2)
- Additional disk space for source, dependencies, build outputs and data. The merged ROS 2 bag alone is 2.46 GiB; the original ROS 1 recordings are substantially larger.

```bash
sudo apt update
sudo apt install -y git python3-venv python3-colcon-common-extensions python3-rosdep \
  libceres-dev libgoogle-glog-dev libeigen3-dev libopencv-dev libboost-dev \
  libboost-filesystem-dev libboost-program-options-dev libboost-system-dev \
  ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-tf2-ros ros-jazzy-rviz2
```

---

## 3. Clone, patch and build

All commands below assume the project folder is `~/eece5554_proj`. Change `PROJ` if yours differs.

```bash
export PROJ=~/eece5554_proj
mkdir -p $PROJ/ros2_ws/src && cd $PROJ/ros2_ws/src
git clone -b ros2_jazzy https://github.com/dongbo19/VINS-MONO-ROS2.git
cd VINS-MONO-ROS2
git checkout b83b9b67980b790c6481e75851c5956c80a63e9a
```

Apply the patch. Run this from inside `VINS-MONO-ROS2/` and copy the **whole** block, through the closing `PATCH` line:

<details>
<summary><b>Click to expand the patch</b> (~210 lines)</summary>

```bash
git apply --ignore-whitespace <<'PATCH'
diff --git a/camera_model/include/camodocal/gpl/EigenQuaternionParameterization.h b/camera_model/include/camodocal/gpl/EigenQuaternionParameterization.h
index 3d08f0e..a044810 100755
--- a/camera_model/include/camodocal/gpl/EigenQuaternionParameterization.h
+++ b/camera_model/include/camodocal/gpl/EigenQuaternionParameterization.h
@@ -3,3 +3,3 @@

-#include "ceres/local_parameterization.h"
+#include "ceres/manifold.h"

@@ -8,3 +8,3 @@ namespace camodocal

-class EigenQuaternionParameterization : public ceres::LocalParameterization
+class EigenQuaternionParameterization : public ceres::Manifold
 {
@@ -15,8 +15,13 @@ public:
                       double* x_plus_delta) const;
-    virtual bool ComputeJacobian(const double* x,
-                                 double* jacobian) const;
-    virtual int GlobalSize() const { return 4; }
-    virtual int LocalSize() const { return 3; }
+    virtual bool PlusJacobian(const double* x,
+                              double* jacobian) const;
+    virtual bool Minus(const double* y, const double* x,
+                       double* y_minus_x) const { return ref_.Minus(y, x, y_minus_x); }
+    virtual bool MinusJacobian(const double* x,
+                               double* jacobian) const { return ref_.MinusJacobian(x, jacobian); }
+    virtual int AmbientSize() const { return 4; }
+    virtual int TangentSize() const { return 3; }

 private:
+    ceres::EigenQuaternionManifold ref_;
     template<typename T>
diff --git a/camera_model/src/calib/CameraCalibration.cc b/camera_model/src/calib/CameraCalibration.cc
index 682fe07..3a1b118 100755
--- a/camera_model/src/calib/CameraCalibration.cc
+++ b/camera_model/src/calib/CameraCalibration.cc
@@ -506,6 +506,6 @@ CameraCalibration::optimize(CameraPtr& camera,

-        ceres::LocalParameterization* quaternionParameterization =
+        ceres::Manifold* quaternionParameterization =
             new EigenQuaternionParameterization;

-        problem.SetParameterization(transformVec.at(i).rotationData(),
+        problem.SetManifold(transformVec.at(i).rotationData(),
                                     quaternionParameterization);
diff --git a/camera_model/src/gpl/EigenQuaternionParameterization.cc b/camera_model/src/gpl/EigenQuaternionParameterization.cc
index e97b057..a85508f 100755
--- a/camera_model/src/gpl/EigenQuaternionParameterization.cc
+++ b/camera_model/src/gpl/EigenQuaternionParameterization.cc
@@ -35,4 +35,4 @@ EigenQuaternionParameterization::Plus(const double* x,
 bool
-EigenQuaternionParameterization::ComputeJacobian(const double* x,
-                                                 double* jacobian) const
+EigenQuaternionParameterization::PlusJacobian(const double* x,
+                                              double* jacobian) const
 {
diff --git a/feature_tracker/launch/vins_feature_tracker.launch.py b/feature_tracker/launch/vins_feature_tracker.launch.py
index 7560366..a84cf28 100755
--- a/feature_tracker/launch/vins_feature_tracker.launch.py
+++ b/feature_tracker/launch/vins_feature_tracker.launch.py
@@ -10,5 +10,6 @@ def generate_launch_description():

+    # relative to config_pkg/config, e.g. config:=cam2_imu/cam2_imu_config.yaml
+    config_arg = DeclareLaunchArgument('config', default_value='euroc/euroc_config.yaml')
     config_path = PathJoinSubstitution([
-        config_pkg_path,
-        'config/euroc/euroc_config.yaml'
+        config_pkg_path, 'config', LaunchConfiguration('config')
     ])
@@ -48,2 +49,3 @@ def generate_launch_description():
     return LaunchDescription([
+        config_arg,
         LogInfo(msg=['[feature tracker launch] config path: ', config_path]),
diff --git a/pose_graph/src/pose_graph.cpp b/pose_graph/src/pose_graph.cpp
index 282d1c4..025eeca 100755
--- a/pose_graph/src/pose_graph.cpp
+++ b/pose_graph/src/pose_graph.cpp
@@ -441,3 +441,3 @@ void PoseGraph::optimize4DoF()
             //loss_function = new ceres::CauchyLoss(1.0);
-            ceres::LocalParameterization* angle_local_parameterization =
+            ceres::Manifold* angle_local_parameterization =
                 AngleLocalParameterization::Create();
diff --git a/pose_graph/src/pose_graph.h b/pose_graph/src/pose_graph.h
index 3ad11c1..fbab95a 100755
--- a/pose_graph/src/pose_graph.h
+++ b/pose_graph/src/pose_graph.h
@@ -102,4 +102,4 @@ class AngleLocalParameterization {
   template <typename T>
-  bool operator()(const T* theta_radians, const T* delta_theta_radians,
-                  T* theta_radians_plus_delta) const {
+  bool Plus(const T* theta_radians, const T* delta_theta_radians,
+            T* theta_radians_plus_delta) const {
     *theta_radians_plus_delta =
@@ -110,5 +110,10 @@ class AngleLocalParameterization {

-  static ceres::LocalParameterization* Create() {
-    return (new ceres::AutoDiffLocalParameterization<AngleLocalParameterization,
-                                                     1, 1>);
+  template <typename T>
+  bool Minus(const T* y, const T* x, T* y_minus_x) const {
+    *y_minus_x = NormalizeAngle(*y - *x);
+    return true;
+  }
+
+  static ceres::Manifold* Create() {
+    return (new ceres::AutoDiffManifold<AngleLocalParameterization, 1, 1>);
   }
diff --git a/vins_estimator/launch/euroc.launch.py b/vins_estimator/launch/euroc.launch.py
index 693fac4..cd6f37b 100755
--- a/vins_estimator/launch/euroc.launch.py
+++ b/vins_estimator/launch/euroc.launch.py
@@ -10,5 +10,6 @@ def generate_launch_description():

+    # relative to config_pkg/config, e.g. config:=cam2_imu/cam2_imu_config.yaml
+    config_arg = DeclareLaunchArgument('config', default_value='euroc/euroc_config.yaml')
     config_path = PathJoinSubstitution([
-        config_pkg_path,
-        'config/euroc/euroc_config.yaml'
+        config_pkg_path, 'config', LaunchConfiguration('config')
     ])
@@ -57,2 +58,3 @@ def generate_launch_description():
     return LaunchDescription([
+        config_arg,
         LogInfo(msg=['[vins estimator launch] config path: ', config_path]),
diff --git a/vins_estimator/src/estimator.cpp b/vins_estimator/src/estimator.cpp
index 3c504e6..4337df8 100755
--- a/vins_estimator/src/estimator.cpp
+++ b/vins_estimator/src/estimator.cpp
@@ -679,3 +679,3 @@ void Estimator::optimization()
     {
-        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
+        ceres::Manifold *local_parameterization = new PoseLocalParameterization();
         problem.AddParameterBlock(para_Pose[i], SIZE_POSE, local_parameterization);
@@ -685,3 +685,3 @@ void Estimator::optimization()
     {
-        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
+        ceres::Manifold *local_parameterization = new PoseLocalParameterization();
         problem.AddParameterBlock(para_Ex_Pose[i], SIZE_POSE, local_parameterization);
@@ -773,3 +773,3 @@ void Estimator::optimization()
         //printf("set relocalization factor! \n");
-        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
+        ceres::Manifold *local_parameterization = new PoseLocalParameterization();
         problem.AddParameterBlock(relo_Pose, SIZE_POSE, local_parameterization);
diff --git a/vins_estimator/src/factor/pose_local_parameterization.cpp b/vins_estimator/src/factor/pose_local_parameterization.cpp
index cb6d944..0a8fca2 100755
--- a/vins_estimator/src/factor/pose_local_parameterization.cpp
+++ b/vins_estimator/src/factor/pose_local_parameterization.cpp
@@ -19,3 +19,3 @@ bool PoseLocalParameterization::Plus(const double *x, const double *delta, doubl
 }
-bool PoseLocalParameterization::ComputeJacobian(const double *x, double *jacobian) const
+bool PoseLocalParameterization::PlusJacobian(const double *x, double *jacobian) const
 {
@@ -27 +27,20 @@ bool PoseLocalParameterization::ComputeJacobian(const double *x, double *jacobia
 }
+
+bool PoseLocalParameterization::Minus(const double *y, const double *x, double *y_minus_x) const
+{
+    Eigen::Map<const Eigen::Vector3d> px(x), py(y);
+    Eigen::Map<const Eigen::Quaterniond> qx(x + 3), qy(y + 3);
+    Eigen::Map<Eigen::Vector3d> dp(y_minus_x), dth(y_minus_x + 3);
+    dp = py - px;
+    Eigen::Quaterniond dq = qx.inverse() * qy;
+    if (dq.w() < 0) dq.coeffs() *= -1.0;
+    dth = 2.0 * dq.vec();
+    return true;
+}
+bool PoseLocalParameterization::MinusJacobian(const double *x, double *jacobian) const
+{
+    Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> j(jacobian);
+    j.leftCols<6>().setIdentity();
+    j.rightCols<1>().setZero();
+    return true;
+}
diff --git a/vins_estimator/src/factor/pose_local_parameterization.h b/vins_estimator/src/factor/pose_local_parameterization.h
index b9d856c..8e122cc 100755
--- a/vins_estimator/src/factor/pose_local_parameterization.h
+++ b/vins_estimator/src/factor/pose_local_parameterization.h
@@ -6,8 +6,11 @@

-class PoseLocalParameterization : public ceres::LocalParameterization
+// Ported from ceres::LocalParameterization (removed in Ceres 2.2) to ceres::Manifold.
+class PoseLocalParameterization : public ceres::Manifold
 {
     virtual bool Plus(const double *x, const double *delta, double *x_plus_delta) const;
-    virtual bool ComputeJacobian(const double *x, double *jacobian) const;
-    virtual int GlobalSize() const { return 7; };
-    virtual int LocalSize() const { return 6; };
+    virtual bool PlusJacobian(const double *x, double *jacobian) const;
+    virtual bool Minus(const double *y, const double *x, double *y_minus_x) const;
+    virtual bool MinusJacobian(const double *x, double *jacobian) const;
+    virtual int AmbientSize() const { return 7; };
+    virtual int TangentSize() const { return 6; };
 };
diff --git a/vins_estimator/src/initial/initial_sfm.cpp b/vins_estimator/src/initial/initial_sfm.cpp
index 6fbcc17..5a92035 100755
--- a/vins_estimator/src/initial/initial_sfm.cpp
+++ b/vins_estimator/src/initial/initial_sfm.cpp
@@ -233,3 +233,3 @@ bool GlobalSFM::construct(int frame_num, Quaterniond* q, Vector3d* T, int l,
 	ceres::Problem problem;
-	ceres::LocalParameterization* local_parameterization = new ceres::QuaternionParameterization();
+	ceres::Manifold* local_parameterization = new ceres::QuaternionManifold();
 	//cout << " begin full BA " << endl;
diff --git a/vins_estimator/src/utility/visualization.cpp b/vins_estimator/src/utility/visualization.cpp
index 4592023..ea90c1c 100755
--- a/vins_estimator/src/utility/visualization.cpp
+++ b/vins_estimator/src/utility/visualization.cpp
@@ -167,3 +167,3 @@ void pubOdometry(const Estimator &estimator, const std_msgs::msg::Header &header
         foutC.precision(0);
-        foutC << header.stamp.sec + header.stamp.nanosec * (1e-9) << ",";
+        foutC << (header.stamp.sec * 1e9 + header.stamp.nanosec) << ",";  // ns, matches upstream VINS-Mono
         foutC.precision(5);
PATCH
```
</details>

Check it worked. `git status` should list 12 modified files.

```bash
git status --short
```

---

## 4. Add our cam2 + IMU configs

There are two configs. Create both:

| Config | Use |
|---|---|
| `cam2_imu/cam2_imu_config.yaml` | Baseline, straight from the Kalibr calibration. |
| `cam2_imu/cam2_imu_loop.yaml` | **Recommended.** Same calibration, with tracker and loop-closure settings tuned. It tracked bags `_31b`–`_33` without losing track (§10). |

Still inside `VINS-MONO-ROS2/`, create the baseline:

<details>
<summary><b>Click to expand the config</b></summary>

```bash
mkdir -p config_pkg/config/cam2_imu
cat > config_pkg/config/cam2_imu/cam2_imu_config.yaml <<'EOF'
%YAML:1.0
# VINS-Mono config: camera_array cam2 + /imu/imu_compensated (from Kalibr calib, EECE5554)

#common parameters
imu_topic: "/imu/imu_compensated"
image_topic: "/camera_array/cam2/image_raw"
output_path: "/tmp/vins_output"

#camera calibration (Kalibr pinhole-radtan)
model_type: PINHOLE
camera_name: camera
image_width: 720
image_height: 540
distortion_parameters:
   k1: -2.115326418280e-01
   k2: 1.735585762515e-01
   p1: 1.321930248275e-03
   p2: -8.849967839401e-05
projection_parameters:
   fx: 8.907401601962e+02
   fy: 8.910429525910e+02
   cx: 3.655319985250e+02
   cy: 2.792343188447e+02

# Extrinsics camera -> IMU (= inverse of Kalibr T_cam_imu)
estimate_extrinsic: 0   # 0 trust values below, 1 refine them online, 2 calibrate from scratch
extrinsicRotation: !!opencv-matrix   # imu^R_cam
   rows: 3
   cols: 3
   dt: d
   data: [-0.014717448030, -0.002915514159, 0.999887441916, 0.999877234979, 0.005334606125, 0.014732852664, -0.005376959512, 0.999981520707, 0.002836644447]
extrinsicTranslation: !!opencv-matrix   # imu^t_cam [m]
   rows: 3
   cols: 1
   dt: d
   data: [0.057462008530, -0.247907160029, -0.003942073229]

#feature tracker parameters
max_cnt: 150            # max number of features
min_dist: 30            # min distance between features [px]
freq: 10                # tracking publish rate [Hz]
F_threshold: 1.0        # RANSAC threshold [px]
show_track: 1           # publish /feature_tracker/feature_img
equalize: 0             # 1 if images are too dark/bright
fisheye: 0

#optimization parameters
max_solver_time: 0.04   # [s]
max_num_iterations: 8
keyframe_parallax: 10.0 # [px]

#imu parameters (Kalibr imu_params.yaml values x10)
acc_n: 1.412660e-02
gyr_n: 7.779710e-04
acc_w: 1.900570e-04
gyr_w: 3.317121e-06
g_norm: 9.81007

#loop closure parameters
loop_closure: 1
load_previous_pose_graph: 0
fast_relocalization: 0
pose_graph_save_path: "/tmp/vins_output/"
support_path: "unused"  # pose_graph uses the support_file launch parameter instead

#camera-IMU time offset (image clock + td = IMU clock), Kalibr timeshift_cam_imu
estimate_td: 1
td: 0.010900

#rolling shutter parameters
rolling_shutter: 0
rolling_shutter_tr: 0

#visualization parameters
save_image: 1
visualize_imu_forward: 0
visualize_camera_size: 0.4
EOF
```
</details>

Then create the tuned config. It's a copy of the baseline with six values changed:

```bash
C=config_pkg/config/cam2_imu
cp $C/cam2_imu_config.yaml $C/cam2_imu_loop.yaml
sed -i \
 -e 's|^# VINS-Mono config: .*|# VINS-Mono config: cam2 + IMU, tuned for loop closure (params only; base = cam2_imu_config.yaml)|' \
 -e 's|^max_cnt: 150 .*|max_cnt: 200            # was 150: more tracked points -> more 2D-3D matches for loop PnP (needs >25)|' \
 -e 's|^min_dist: 30 .*|min_dist: 25            # was 30: allow denser features|' \
 -e 's|^freq: 10 .*|freq: 20                # was 10: use every camera frame (cam2 is 20 Hz) -> better tracking in turns|' \
 -e 's|^equalize: 0 .*|equalize: 1             # was 0: CLAHE, steadier features/descriptors under lighting changes|' \
 -e 's|^keyframe_parallax: 10.0 .*|keyframe_parallax: 8.0  # was 10: more keyframes -> more loop-closure candidates|' \
 -e 's|^fast_relocalization: 0|fast_relocalization: 1   # was 0: feed detected loops back into the sliding-window estimator|' \
 $C/cam2_imu_loop.yaml
diff $C/cam2_imu_config.yaml $C/cam2_imu_loop.yaml   # should show exactly these 7 lines changed
```

| Parameter | Baseline → tuned | Why |
|---|---|---|
| `freq` | 10 → 20 | cam2 runs at 20 Hz; the baseline used only every other frame. All frames help in turns. |
| `max_cnt` / `min_dist` | 150 / 30 → 200 / 25 | More features, so more matches for tracking and loop verification (a loop needs > 25 matched points). |
| `equalize` | 0 → 1 | Evens out image brightness (CLAHE). |
| `keyframe_parallax` | 10 → 8 | More keyframes, so more loop-closure candidates. |
| `fast_relocalization` | 0 → 1 | A detected loop also corrects the live estimator, not only the separate loop-corrected trajectory. |

Then install the ROS dependencies and build:

```bash
cd $PROJ/ros2_ws
source /opt/ros/jazzy/setup.bash
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The build should end with `Summary: 7 packages finished`.

> Launch files read the config from `install/`, not `src/`. **After editing the config, rebuild it** with
> `colcon build --packages-select config_pkg`.

---

## 5. Add the helper scripts

These four files sit in the project folder. They convert the bags, run every bag in tmux, and summarize the
trajectories. They aren't VINS code: they're plain bash/Python that start the ROS nodes and read the CSVs VINS
writes.

| File | What it does |
|---|---|
| `convert_bags.sh` | Converts every `bags/*.bag` (ROS 1) into `bags_ros2/` (ROS 2), keeping only cam2 + IMU. Skips bags that are already converted. |
| `run_all_tmux.sh` | Runs VINS-Mono on **all** bags in a tmux session (§7.2) and writes `results/.../summary.txt`. |
| `tools/traj_summary.py` | Stats for a whole trajectory CSV: poses, time span, path length, start→end, extent, largest single step. |
| `tools/split_by_bag.py` | Cuts one continuous trajectory into one CSV per bag (using each bag's start time and duration) and prints the same stats per bag. |

Install the Python packages and tmux, then create the files. Copy each block whole.

```bash
cd $PROJ
sudo apt install -y tmux
python3 -m venv .venv && .venv/bin/pip install rosbags numpy pyyaml
mkdir -p tools
```

<details>
<summary><b>convert_bags.sh</b></summary>

```bash
cat > convert_bags.sh <<'EOF'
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
EOF
chmod +x convert_bags.sh
```
</details>

<details>
<summary><b>run_all_tmux.sh</b> (~200 lines)</summary>

```bash
cat > run_all_tmux.sh <<'EOF'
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
EOF
chmod +x run_all_tmux.sh
```
</details>

<details>
<summary><b>tools/traj_summary.py</b></summary>

```bash
cat > tools/traj_summary.py <<'EOF'
"""Summarize VINS-Mono CSV trajectories (no ground truth): poses, duration, path length, extent."""
import sys
import numpy as np

for path in sys.argv[1:]:
    try:
        a = np.loadtxt(path, delimiter=",", usecols=range(8), ndmin=2)
    except (OSError, ValueError):
        print(f"{path.split('/')[-1]}: missing or empty")
        continue
    if len(a) == 0:
        print(f"{path.split('/')[-1]}: empty")
        continue
    t, p = a[:, 0] * 1e-9, a[:, 1:4]
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    print(f"{path.split('/')[-1]}: {len(a)} poses over {t[-1]-t[0]:.1f}s, "
          f"path {seg.sum():.2f} m, start->end {np.linalg.norm(p[-1]-p[0]):.2f} m, "
          f"extent xyz {np.round(np.ptp(p, axis=0), 2)} m, max step {seg.max() if len(seg) else 0:.3f} m")
EOF
```
</details>

<details>
<summary><b>tools/split_by_bag.py</b></summary>

```bash
cat > tools/split_by_bag.py <<'EOF'
"""Split one continuous VINS-Mono CSV into per-bag pieces using each ROS 2 bag's time range.

usage: split_by_bag.py <vins_result.csv> <ros2_bag_dir> [<ros2_bag_dir> ...]
Writes <csv_dir>/<bag_name>_<csv_name> for each bag and prints per-bag stats.
"""
import sys
from pathlib import Path
import numpy as np
import yaml

csv = Path(sys.argv[1])
try:
    lines = [l for l in csv.read_text().splitlines() if l.strip()]
except OSError:
    sys.exit(f"{csv.name}: missing")
if not lines:
    sys.exit(f"{csv.name}: empty")
t = np.array([float(l.split(",")[0]) for l in lines])          # ns
p = np.array([[float(x) for x in l.split(",")[1:4]] for l in lines])

for bag in sys.argv[2:]:
    info = yaml.safe_load((Path(bag) / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    t0 = info["starting_time"]["nanoseconds_since_epoch"]
    t1 = t0 + info["duration"]["nanoseconds"]
    m = (t >= t0) & (t <= t1)
    name = Path(bag).name
    if not m.any():
        print(f"  {name}: no poses")
        continue
    (csv.parent / f"{name}_{csv.name}").write_text("\n".join(np.array(lines)[m]) + "\n")
    q = p[m]
    seg = np.linalg.norm(np.diff(q, axis=0), axis=1) if len(q) > 1 else np.zeros(1)
    dur = (t1 - t0) * 1e-9
    print(f"  {name}: {m.sum()} poses ({m.sum() / dur:.1f}/s over {dur:.1f}s), path {seg.sum():.1f} m, "
          f"start->end {np.linalg.norm(q[-1] - q[0]):.1f} m, max step {seg.max():.2f} m"
          + ("   <-- jumps > 1 m, tracking likely lost" if seg.max() > 1.0 else ""))
EOF
```
</details>

---

## 6. Get and convert the bags

**Already have the merged ROS 2 bag?** Download the complete
[`all_bags` folder](https://drive.google.com/drive/folders/1r3Xa_wXCNvud80VFpjIQeHTXx6BkdPDO)
and keep `all_bags.db3` and `metadata.yaml` together. It is all four pieces below merged into one
112.5 s ROS 2 bag with only cam2 + IMU, so you can skip this conversion and run it directly (§7).

The commands below apply only to the original ROS 1 recordings, which are not included in this
repository. If you have those files, place them in `$PROJ/bags/`:

```
bags/2023-03-14-12-12-59_31b.bag   #  5.7 GB, 17 s
bags/2023-03-14-12-13-30_32.bag    # 10.7 GB, 32 s
bags/2023-03-14-12-14-02_33.bag    # 10.7 GB, 32 s
bags/2023-03-14-12-14-34_34.bag    # 10.7 GB, 32 s
```

The four bags are **one continuous recording split into pieces**: each starts one sample after the previous one
ends (50 ms for images, 5 ms for IMU). Filename order is time order.

ROS 2 can't play ROS 1 bags. Convert them all:

```bash
cd $PROJ && ./convert_bags.sh
```

It keeps **only the two topics VINS-Mono uses**, so each output is 380–710 MB instead of 5–11 GB. When new bags
are added to `bags/`, run it again: bags already converted are skipped. `run_all_tmux.sh` also runs it
automatically.

- To keep other topics: `TOPICS="/camera_array/cam0/image_raw /imu/imu_compensated" ./convert_bags.sh`, or
  `TOPICS=all ./convert_bags.sh`.
- To re-convert a bag, delete its folder in `bags_ros2/` first.

Check a converted bag. It should show 2 topics, about 340 images and 3400 IMU messages for `_31b` (about 640 and
6400 for the 32 s bags):

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag info bags_ros2/2023-03-14-12-12-59_31b
```

<details>
<summary>All topics in the original bags</summary>

| Topic | Type | Rate |
|---|---|---|
| `/camera_array/cam0…cam6/image_raw` | Image, 720×540 bgr8 | 20 Hz |
| `/imu/imu_compensated`, `/imu/imu_uncompensated` | Imu | 200 Hz |
| `/zed2i/zed_node/left_raw/image_raw_color` (and right) | Image, 1280×720 bgra8 | 15 Hz |
| `/zed2i/zed_node/imu/data_raw` | Imu | 200 Hz |
| `/ouster/points` | PointCloud2 | 10 Hz |
| `/ouster/imu` | Imu | 100 Hz |

The bags contain no `camera_info` or `/tf_static`. All calibration comes from our Kalibr results (§9).
</details>

---

## 7. Run VINS-Mono

### 7.1 One bag by hand (three terminals)

Open three terminals and run this in each one first:

```bash
export PROJ=~/eece5554_proj
source /opt/ros/jazzy/setup.bash && source $PROJ/ros2_ws/install/setup.bash
```

```bash
# Terminal 1: feature tracker + RViz2
ros2 launch feature_tracker vins_feature_tracker.launch.py config:=cam2_imu/cam2_imu_loop.yaml

# Terminal 2: estimator + pose graph (loop closure)
ros2 launch vins_estimator euroc.launch.py config:=cam2_imu/cam2_imu_loop.yaml

# Terminal 3: play the data once terminals 1 and 2 are running
ros2 bag play $PROJ/bags_ros2/2023-03-14-12-12-59_31b          # add --rate 0.5 for half speed
```

Use `cam2_imu/cam2_imu_config.yaml` in both launch commands for the baseline. When terminal 2 prints
`Initialization finish!`, the estimator is tracking. Stop terminals 1 and 2 with Ctrl+C once the bag finishes.

### 7.2 All bags with one command (tmux)

```bash
cd $PROJ
CONFIG=cam2_imu/cam2_imu_loop.yaml ./run_all_tmux.sh
```

The script:

1. Converts any new `bags/*.bag` (§6).
2. Starts the feature tracker (+ RViz2) and the estimator + pose graph **once**.
3. Plays **every** bag in `bags_ros2/` in filename (= time) order, back to back. **The nodes are not restarted
   between bags**, so VINS treats them as the one continuous recording they are. Only the `bag` window is
   replaced between bags.
4. Stops the nodes, copies the CSVs and logs to `results/sequential/` and prints the summary (§8).

It opens a tmux session `vins` with these windows (switch with `Ctrl-b n` / `Ctrl-b p` or by clicking; the mouse
is on):

| Window | Contents |
|---|---|
| `control` | Progress and the final summary. This is where you land. |
| `tracker` | feature tracker (+ RViz2) |
| `estimator` | vins_estimator + pose_graph |
| `bag` | `ros2 bag play` for the current bag |

Options (environment variables or arguments):

| Command | Effect |
|---|---|
| `./run_all_tmux.sh` | All bags, **baseline** config (the default `CONFIG`). |
| `CONFIG=cam2_imu/cam2_imu_loop.yaml ./run_all_tmux.sh` | All bags, tuned config (recommended). |
| `RATE=0.5 ./run_all_tmux.sh` | Play at half speed (useful if the CPU can't keep up, especially with `freq: 20`). |
| `HEADLESS=1 ./run_all_tmux.sh` | No RViz. |
| `RESTART=1 ./run_all_tmux.sh` | Each bag on its own: nodes restarted for every bag, results in `results/<bag>/`. |
| `./run_all_tmux.sh bags_ros2/A bags_ros2/B` | Only these bags, in this order. |
| `./run_all_tmux.sh /path/to/all_bags` | Run the merged bag from Google Drive (§6) instead. The per-bag split in `summary.txt` then shows one piece. |
| `STARTUP_WAIT=10 ./run_all_tmux.sh` | Wait longer for the nodes to start before the first bag (default 6 s). |
| `SESSION=other ./run_all_tmux.sh` | Use another tmux session name. |
| `./run_all_tmux.sh --kill` | Stop the session and any leftover VINS nodes. |

- `Ctrl-b d` detaches (it keeps running); `tmux attach -t vins` re-attaches.
- If a `vins` session already exists, the script refuses to start. Exit it or run `./run_all_tmux.sh --kill`.
- **Each run overwrites `results/sequential/`.** Copy it first if you want to keep it, e.g.
  `cp -r results/sequential results/sequential_baseline`.

**What to look at in RViz:**

| Topic | Shows |
|---|---|
| `/feature_tracker/feature_img` | cam2 image with tracked features |
| `/vins_estimator/path` | VIO trajectory |
| `/pose_graph/pose_graph_path` | trajectory after loop closure |
| `/pose_graph/match_image` | a loop candidate being matched (only appears when one is found) |
| `/vins_estimator/point_cloud` | triangulated landmarks |

If a panel is empty, compare its topic with `ros2 topic list`.

---

## 8. Outputs and the summary

VINS itself writes two files to `/tmp/vins_output/` (set by `output_path` in the config) and **overwrites them
every run**:

| File | Written by | Contents |
|---|---|---|
| `vins_result_no_loop.csv` | `vins_estimator` | VIO poses, one per processed frame: `t_ns, x, y, z, qw, qx, qy, qz, vx, vy, vz` |
| `vins_result_loop.csv` | `pose_graph` | Pose-graph keyframe estimates: `t_ns, x, y, z, qw, qx, qy, qz` (8 columns) |

The loop-named CSV can contain keyframes even without an accepted loop closure. Its presence is not
evidence that a loop was verified; check `grep -c "detect loop"` (below).

Poses are in VINS's world frame: gravity-aligned, with its origin at the first pose. They are **not** in the
vehicle frame.

`run_all_tmux.sh` copies everything into `results/sequential/`:

| File | Contents |
|---|---|
| `vins_result_no_loop.csv`, `vins_result_loop.csv` | The full trajectory over all bags |
| `<bag>_vins_result_no_loop.csv` | The trajectory cut to that bag's time range |
| `estimator.log`, `feature_tracker.log`, `bag_play_<bag>.log` | Node and playback output |
| `config_used.yaml` | The exact config of this run |
| `summary.txt` | The summary below |

Example `summary.txt` (tuned config):

```
mode: sequential (nodes kept running)   config: cam2_imu/cam2_imu_loop.yaml   rate: 1.0
initialized: yes (3x)
crash: no
warning: image discontinue x1 (tracker reset)

whole run:
vins_result_no_loop.csv: 2090 poses over 111.1s, path 216.02 m, start->end 4.92 m, extent xyz [71.72 68.13  0.69] m, max step 92.669 m
vins_result_loop.csv: 368 poses over 109.5s, path 211.18 m, start->end 4.49 m, extent xyz [71.45 67.93  0.69] m, max step 93.705 m

per bag (VIO, no loop):
  2023-03-14-12-12-59_31b: 314 poses (18.5/s over 17.0s), path 6.9 m, start->end 3.6 m, max step 0.23 m
  2023-03-14-12-13-30_32: 598 poses (18.8/s over 31.8s), path 7.1 m, start->end 5.3 m, max step 0.07 m
  2023-03-14-12-14-02_33: 635 poses (19.9/s over 31.9s), path 6.6 m, start->end 5.5 m, max step 0.07 m
  2023-03-14-12-14-34_34: 543 poses (17.0/s over 31.9s), path 191.6 m, start->end 7.6 m, max step 92.67 m   <-- jumps > 1 m, tracking likely lost
```

How to read it:

| Line | Meaning |
|---|---|
| `initialized: yes (Nx)` | Count of `Initialization finish!` in `estimator.log`. More than 1 means VINS reset and re-initialized (after `failure detection!` / `system reboot!`, or a tracker reset). |
| `crash` | Whether a node died (`process has died` in the logs). |
| `image discontinue` | The feature tracker saw a time gap and reset. |
| `path` | Sum of distances between consecutive poses. |
| `start->end` | Straight-line distance from first to last pose. |
| `max step` | Largest jump between two consecutive poses. At 10–20 poses/s, a step over 1 m is a jump, not real motion, so the bag is flagged. |

There's no ground truth, so these are **sanity checks, not accuracy**: they show whether a trajectory is
smooth and plausible, not whether it's right. A reset puts the position back near the origin, so after a reset
the whole-run `start->end` is meaningless.

To check whether loop closure fired in a run:

```bash
grep -c "detect loop" results/sequential/estimator.log
```

---

## 9. Calibration details

The configs in §4 come from our Kalibr calibration of cam2 + `/imu/imu_compensated`. The mapping:

| VINS field | Source |
|---|---|
| `distortion_parameters`, `projection_parameters` | Kalibr cam2 `distortion_coeffs` (radtan) and `intrinsics` |
| `extrinsicRotation`, `extrinsicTranslation` | **Inverse** of Kalibr `T_cam_imu`. VINS wants camera→IMU. |
| `td: 0.0109` | Kalibr `timeshift_cam_imu`, with `estimate_td: 1` so VINS refines it online |
| `acc_n, gyr_n, acc_w, gyr_w` | Kalibr `imu_params.yaml` noise densities and random walks **× 10** |

The 10× inflation is standard practice, because raw Kalibr IMU noise values are too optimistic for VINS.

To use a different camera, convert its topic (§6), then copy the config with a new `image_topic`, intrinsics
and extrinsics, and rebuild `config_pkg`.

---

## 10. Results so far and known issues

All runs: four bags played back to back with `run_all_tmux.sh`, rate 1.0. No ground truth, so numbers are
estimated distances, not errors.

| | Baseline config | Tuned config (`cam2_imu_loop.yaml`) |
|---|---|---|
| `_31b` (17 s) | Tracks every run. Path 4.3–10.3 m depending on the run. | Tracks. Path 6.9 m, max step 0.23 m. |
| `_32`–`_33` (64 s) | Lost track in most runs (jumps of 1–447 m); one run tracked both. | Tracks both. Max step 0.07 m. |
| `_34` (32 s) | Lost track in 2 of 3 full runs. | Loses track: `failure detection!` → `system reboot!`, a 92 m jump, then re-initializes. |
| Loops detected | 0 | 0 |

- **The baseline is not repeatable.** The same config on the same data gave very different results from run to
  run (e.g. one run failed only in `_34`, the next from `_32` on with a 447 m jump). Compare configs over
  several runs, not one.
- **Loop closure never fires, and can't on this data.** Loop closure needs the camera to see a place again. An
  offline image check (ORB matching with RANSAC between all cam2 frames ≥ 20 s apart, 2 frames/s) found no
  revisit: the best pair had 23 consistent matches, chance level, and the pairs show different places. The
  platform turns a full circle over the recording (integrated gyro ≈ −362°), but cam2 never sees the same view
  again. No parameter can change that. It needs a route that returns to its start, or a camera that looks back.
- **Bag `_34` is where the tuned config breaks**, and the baseline often does too. It contains the second large turn, in a
  low-texture corridor. Watch `/feature_tracker/feature_img` there to see the features drop out.
- **Scale is unverified.** The first three bags together come out at about 20 m over 80 s. Compare with a known
  distance (floor plan or tape measure) before reporting distances.
- **Bag `_32` crashed once, in an early single-bag test at full speed.** About 7 s in, the tracker logged
  `image discontinue! reset the feature tracker!` and `vins_estimator` segfaulted (exit -11) on restart. It
  hasn't crashed in the back-to-back runs. Cause not confirmed (dropped messages are suspected); try
  `RATE=0.5`.
- **VINS-Mono can't run camera-only.** It is tightly coupled VIO, and both initialization and optimization
  need the IMU. A camera-only baseline needs a monocular system such as ORB-SLAM3 (monocular mode), which gives
  a trajectory only up to scale.
- **`git apply` fails:** make sure you're at the exact commit in §1 with no other edits (`git status` is clean),
  and that you copied the whole patch block.
- **Ceres errors about `local_parameterization.h`:** the patch wasn't applied (§3).

---

## 11. Merged-Bag Baseline Experiment (2026-12-09)

**Takeaway:** the merged bag was played to completion and VIO poses were produced near
the end of the input. However, **four adjacent VIO pose steps exceeded 1 m**. This run
does not establish stable or accurate localization, and it is not evidence that merging
the bags fixed the previously reported tracking problems.

[Read the English report (PDF)](results/2026-12-09-merged-bag-baseline/report.pdf)
 · [Download the VIO CSV](results/2026-12-09-merged-bag-baseline/vins_result_no_loop.csv)
 · [Inspect the machine-readable summary](results/2026-12-09-merged-bag-baseline/summary.json)

![Estimated VIO trajectory and pose-graph keyframes, with estimated height over sensor time. No ground truth is plotted.](results/2026-12-09-merged-bag-baseline/trajectory.png)

### Dataset and protocol

- **Input:** one merged ROS 2 SQLite bag, `all_bags.db3`, containing the four source
  recordings ending in `_31b`, `_32`, `_33`, and `_34`.
- **Data access:** download both files from the
  [shared merged-bag folder](https://drive.google.com/drive/folders/1r3Xa_wXCNvud80VFpjIQeHTXx6BkdPDO).
  The 2.46 GiB bag is **not** committed to GitHub. Its recorded SHA-256 and full source
  filenames are in [dataset.json](results/2026-12-09-merged-bag-baseline/dataset.json).
- **Topics:** 2,250 images on `/camera_array/cam2/image_raw` at 20 Hz
  (720 x 540, `bgr8`), and 22,507 messages on `/imu/imu_compensated` at 200 Hz.
  The recorded bag duration is **112.529886822 s**.
- **Implementation:** the pinned `b83b9b67980b790c6481e75851c5956c80a63e9a`
  ROS 2 port, with the Ceres 2.2, launch-argument and CSV timestamp patch documented above.
- **Configuration:** the README baseline calibration and noise settings,
  feature-publication target **10 Hz**, loop closure enabled, and no previously
  loaded pose graph. This is **not** a reproduction of an earlier tuned 20 Hz run.
- **Execution:** one continuous **1.0x** playback, with no ROS node restart between
  source clips, on ARM64 Ubuntu 24.04 / ROS 2 Jazzy. RViz was disabled.
  The effective resource limits were **2 CPU cores and 3 GiB RAM**.
- **Scope:** one completed 5 s smoke run followed by one full baseline playback;
  no parameter sweep, repeated-trial reliability study, ground-truth evaluation
  or matched comparison with the paper's benchmark was performed.

### Recorded results

| Measurement | Observed result |
|---|---|
| Full input playback | Completed; player exit code 0 |
| Playback wall time | 112.88 s at requested rate 1.0x |
| Valid VIO poses | 1,112 |
| First / last VIO pose, relative to bag start | 1.33 s / 112.43 s |
| First-to-last VIO output span | 111.10 s |
| Largest adjacent VIO position step | 1.211 m over 0.100 s, at approximately 43.23 s |
| Adjacent VIO steps above the group's 1 m warning criterion | 4 |
| Reset or node-crash evidence during playback | Not observed |
| Geometrically verified loop-optimization evidence in this run's logs | Not observed; exact closure count is not measured |
| Overall recorded status | `completed_with_shutdown_anomalies` |

The output span is **not** proof that every input message was processed or that tracking
was continuously correct. The VIO CSV's summed path length is 109.38 m and its start-to-end
displacement is 33.37 m; these are **estimates, not localization errors or measured travel
distances**. Pose corrections and jumps can make summed distances physically misleading.

### Large adjacent-pose steps

| Time from bag start (s) | VIO position step (m) | Timestamp interval (s) |
|---|---|---|
| 43.13 | 1.090 | 0.100 |
| 43.23 | 1.211 | 0.100 |
| 60.33 | 1.205 | 0.100 |
| 65.13 | 1.128 | 0.100 |

The **1 m criterion is a project-specific warning/failure indicator**, not a universal
accuracy threshold. These events must be reported even though playback reached the end.
Their cause has not been isolated. Input inspection found no duplicate or backward
sensor-header timestamps, no header gaps above three nominal sampling periods, and
no non-finite IMU measurements; that alone does not establish correct timing,
calibration or estimator behavior.

### Loop-closure interpretation

The plot's orange curve and `vins_result_loop.csv` contain **pose-graph keyframes**.
They do not, by themselves, prove that a geometrically verified loop closure occurred.
This run's logs contain no observed `optimize pose graph` marker, so an exact closure
count is not reported. This observation **does not contradict the loop closure reported
in our teammate's earlier demo**, which is a different run.

The pose-graph CSV contains 272 keyframes, while the VIO CSV contains 1,112 poses.
A shorter keyframe path must not be presented as a measured reduction in drift or error.
No reference trajectory is available in this two-topic input.

### Shutdown anomalies, separate from playback

After playback and the bounded output-drain period, the runner intentionally stopped
its own processes. The following unresolved cleanup issues were recorded:

| Node | Recorded termination after intentional stop |
|---|---|
| `feature_tracker` | Required escalation through SIGINT and SIGTERM to SIGKILL; return code -9 |
| `vins_estimator` | SIGABRT after SIGINT; return code -6 |
| `pose_graph` | SIGABRT after SIGINT; return code -6 |

These are **not crashes during input playback**, but they are not clean shutdowns either.
The playback-completion result must not hide these process-lifecycle problems.

### Downloadable evidence

| Artifact | Contents |
|---|---|
| [English report](results/2026-12-09-merged-bag-baseline/report.pdf) | Two-page overview, actual plot, jump details, methods and limitations |
| [VIO CSV](results/2026-12-09-merged-bag-baseline/vins_result_no_loop.csv) | Unmodified numerical output; 11 columns as documented in section 8 |
| [Pose-graph CSV](results/2026-12-09-merged-bag-baseline/vins_result_loop.csv) | Unmodified keyframe output; 8 columns, not proof of loop closure |
| [Summary](results/2026-12-09-merged-bag-baseline/summary.json) and [interpretation](results/2026-12-09-merged-bag-baseline/interpretation.json) | Output metrics, jump events and evidence boundaries |
| [Run manifest](results/2026-12-09-merged-bag-baseline/run.json) and [logs](results/2026-12-09-merged-bag-baseline/logs/) | Recorded process states, termination phases and runtime evidence |
| [Configuration](results/2026-12-09-merged-bag-baseline/effective_config.yaml) | Recorded estimator parameters; only output directories normalized for reuse |
| [Input inspection](results/2026-12-09-merged-bag-baseline/input_quality.json), [dataset identity](results/2026-12-09-merged-bag-baseline/dataset.json) and [environment](results/2026-12-09-merged-bag-baseline/experiment_provenance.json) | Topic counts, timestamp checks, dataset SHA-256 and software/resource details |

The public export normalizes machine-specific paths and omits process IDs. Numerical
CSV data, observed metrics and termination results are unchanged. Configuration hashes
recorded during execution refer to the original local files, not to the path-normalized
public configuration.

### Reproduce the experiment

First complete the pinned source checkout, compatibility patch and cam2 configuration
in sections 1-4. On memory-constrained machines, the five runtime packages can be built
serially from the ROS workspace:

```bash
cd "$PROJ/ros2_ws"
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
  colcon build --packages-select config_pkg camera_model feature_tracker vins_estimator pose_graph \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
```

An initial parallel build exceeded this experiment environment's memory limit; the
serial build succeeded. That was a build-resource issue, not an estimator result.

From a clone of **this fork**, with the installed ROS workspace sourced:

```bash
sudo apt install -y python3-matplotlib python3-yaml
source /opt/ros/jazzy/setup.bash
source "$PROJ/ros2_ws/install/setup.bash"

# Download the whole all_bags folder, including metadata.yaml.
BAG=/absolute/path/to/all_bags

# Use a fresh output directory for each run; existing directories are not overwritten.
python3 tools/run_experiment.py --bag "$BAG" --out results/local-runs/smoke-001 --duration 5
python3 tools/run_experiment.py --bag "$BAG" --out results/local-runs/full-001
```

The [runner](tools/run_experiment.py) uses isolated ROS discovery, waits for compatible
endpoints, starts playback at 1.0x, captures logs and CSVs, and records shutdown anomalies.
Its [analyzer](tools/analyze_run.py) produces a summary and trajectory plot. The
[input inspector](tools/input_quality.py) checks the merged bag and can be run separately.
These utilities support reproduction; they are not a new VINS-Mono algorithm.
Results from a different machine or run may differ.

