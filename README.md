# VINS-Mono on ROS 2 Jazzy: EECE5554 Project

Monocular visual-inertial odometry with **VINS-Mono** on our recorded ROS 1 bags, using
**camera_array cam2** and the **`/imu/imu_compensated`** IMU, on **Ubuntu 24.04 + ROS 2 Jazzy**.

This repository contains the setup guide and recorded experiment artifacts; the VINS-Mono
implementation is the pinned upstream repository in section 1.

**New results:** [Merged-bag baseline experiment (2026-12-09)](#10-merged-bag-baseline-experiment-2026-12-09)
 · [English report (PDF)](results/2026-12-09-merged-bag-baseline/report.pdf)
 · [Recorded outputs and logs](results/2026-12-09-merged-bag-baseline/).

## Contents
1. [Which VINS-Mono repo](#1-which-vins-mono-repo)
2. [Prerequisites](#2-prerequisites)
3. [Clone, patch and build](#3-clone-patch-and-build)
4. [Add our cam2 + IMU config](#4-add-our-cam2--imu-config)
5. [Convert the ROS 1 bags to ROS 2](#5-convert-the-ros-1-bags-to-ros-2)
6. [Run VINS-Mono](#6-run-vins-mono)
7. [Outputs](#7-outputs)
8. [Calibration details](#8-calibration-details)
9. [Known issues and notes](#9-known-issues-and-notes)
10. [Merged-bag baseline experiment (2026-12-09)](#10-merged-bag-baseline-experiment-2026-12-09)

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

## 4. Add our cam2 + IMU config

Still inside `VINS-MONO-ROS2/`, run:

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

## 5. Convert the ROS 1 bags to ROS 2

**Already have the merged ROS 2 bag?** Download the complete
[`all_bags` folder](https://drive.google.com/drive/folders/1r3Xa_wXCNvud80VFpjIQeHTXx6BkdPDO)
and keep `all_bags.db3` and `metadata.yaml` together. Skip this conversion section and
use the reproduction instructions in [section 10](#10-merged-bag-baseline-experiment-2026-12-09).

The commands below apply only to the original ROS 1 recordings, which are not included
in this repository. If you have those files, place them in `$PROJ/bags/`, for example:

```
bags/2023-03-14-12-12-59_31b.bag   # 5.7 GB, 17 s
bags/2023-03-14-12-13-30_32.bag    # 10.7 GB, 32 s
```

ROS 2 can't play ROS 1 bags, so convert them with [`rosbags`](https://pypi.org/project/rosbags/). This
keeps **only the two topics VINS-Mono uses**, so each output is 380–710 MB:

```bash
cd $PROJ
python3 -m venv .venv && .venv/bin/pip install rosbags
mkdir -p bags_ros2
for b in bags/*.bag; do
  .venv/bin/rosbags-convert --src "$b" --dst "bags_ros2/$(basename "$b" .bag)" \
    --include-topic /camera_array/cam2/image_raw /imu/imu_compensated
done
```

- To keep every topic, drop the `--include-topic ...` part.
- If the destination folder already exists, `rosbags-convert` refuses to overwrite it. Delete the folder first.

Check a converted bag. It should show 2 topics, about 340 images and about 3400 IMU messages:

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

The bags contain no `camera_info` or `/tf_static`. All calibration comes from our Kalibr results (§8).
</details>

---

## 6. Run VINS-Mono

Open three terminals and run this in each one first:

```bash
export PROJ=~/eece5554_proj
source /opt/ros/jazzy/setup.bash && source $PROJ/ros2_ws/install/setup.bash
```

```bash
# Terminal 1: feature tracker + RViz2
ros2 launch feature_tracker vins_feature_tracker.launch.py config:=cam2_imu/cam2_imu_config.yaml

# Terminal 2: estimator + pose graph (loop closure)
ros2 launch vins_estimator euroc.launch.py config:=cam2_imu/cam2_imu_config.yaml

# Terminal 3: play the data once terminals 1 and 2 are running
ros2 bag play $PROJ/bags_ros2/2023-03-14-12-12-59_31b
#   for the second bag try half speed:  ros2 bag play $PROJ/bags_ros2/2023-03-14-12-13-30_32 --rate 0.5
```

When terminal 2 prints `Initialization finish!`, the estimator is tracking. That took about 1.4 s on bag `_31b`.
Stop terminals 1 and 2 with Ctrl+C once the bag finishes.

**What to look at in RViz:**

| Topic | Shows |
|---|---|
| `/feature_tracker/feature_img` | cam2 image with tracked features |
| `/vins_estimator/path` | VIO trajectory |
| `/pose_graph/pose_graph_path` | trajectory after loop closure |
| `/vins_estimator/point_cloud` | triangulated landmarks |

If a panel is empty, compare its topic with `ros2 topic list`.

---

## 7. Outputs

VINS writes to `/tmp/vins_output/`, set by `output_path` in the config. **It overwrites these files every run**, so copy them somewhere before the next run:

| File | Contents |
|---|---|
| `vins_result_no_loop.csv` | VIO poses: `t_ns, x, y, z, qw, qx, qy, qz, vx, vy, vz` |
| `vins_result_loop.csv` | Pose-graph keyframe estimates: `t_ns, x, y, z, qw, qx, qy, qz` (8 columns) |

The loop-named CSV can contain keyframes even without an accepted loop closure.
Its presence is not evidence that a loop was verified.

```bash
mkdir -p $PROJ/results/31b && cp /tmp/vins_output/vins_result_*.csv $PROJ/results/31b/
```

Poses are in VINS's world frame: gravity-aligned, with its origin at the first pose. They are **not** in the vehicle frame.

---

## 8. Calibration details

The config in §4 comes from our Kalibr calibration of cam2 + `/imu/imu_compensated`. The mapping:

| VINS field | Source |
|---|---|
| `distortion_parameters`, `projection_parameters` | Kalibr cam2 `distortion_coeffs` (radtan) and `intrinsics` |
| `extrinsicRotation`, `extrinsicTranslation` | **Inverse** of Kalibr `T_cam_imu`. VINS wants camera→IMU. |
| `td: 0.0109` | Kalibr `timeshift_cam_imu`, with `estimate_td: 1` so VINS refines it online |
| `acc_n, gyr_n, acc_w, gyr_w` | Kalibr `imu_params.yaml` noise densities and random walks **× 10** |

The 10× inflation is standard practice, because raw Kalibr IMU noise values are too optimistic for VINS.
These four values are the main tuning knobs.

To use a different camera, convert its topic in §5, then copy the config with a new `image_topic`, intrinsics
and extrinsics, and rebuild `config_pkg`.

---

## 9. Known issues and notes

- **VINS-Mono can't run camera-only.** It is tightly coupled VIO, and both initialization and
  optimization need the IMU. A camera-only baseline needs a monocular system such as ORB-SLAM3 (monocular
  mode), which gives a trajectory only up to scale.
- **Bag `_32` crashed in a test run at full speed.** About 7 s in, the feature tracker logged
  `image discontinue! reset the feature tracker!`, and `vins_estimator` then segfaulted (exit -11) when it
  restarted. The bag's timestamps are clean, so the likely cause is dropped messages when the CPU can't keep
  up. This isn't confirmed. Try `--rate 0.5`.
- **Preliminary result, bag `_31b`:** initialized in about 1.4 s and tracked to the end, with a 5.9 m path
  and about 4.3 m start to end, nearly planar. There's no ground truth, so this is only a sanity check.
- **`git apply` fails:** make sure you're at the exact commit in §1 with no other edits
  (`git status` is clean), and that you copied the whole patch block.
- **Ceres errors about `local_parameterization.h`:** the patch wasn't applied (§3).

---

## 10. Merged-Bag Baseline Experiment (2026-12-09)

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
| [VIO CSV](results/2026-12-09-merged-bag-baseline/vins_result_no_loop.csv) | Unmodified numerical output; 11 columns as documented in section 7 |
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

