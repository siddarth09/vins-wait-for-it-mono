# EECE 5554 Final Project - VINS-Mono

## Project Information

- Author: Benjamin Ikanovic
- Course: EECE 5554 - Robotics Sensing and Navigation
- University: Northeastern University
- Semester: Fall 2026
- Group: 4

## Project Description

This repository contains my individual contributions to the
Group 4 VINS-Mono final project, including independent
implementation, benchmark reproduction, trajectory analysis,
and performance evaluation.

VINS-Mono was implemented using Ubuntu 24.04, ROS 2 Jazzy,
OpenCV, Eigen, and Ceres Solver 2.2.

Two datasets were evaluated:
- EuRoC MAV MH_01_easy
- Northeastern NUFR-M3F merged indoor recording

## Source Repositories

Original VINS-Mono:
https://github.com/HKUST-Aerial-Robotics/VINS-Mono

ROS 2 port:
https://github.com/dongbo19/VINS-MONO-ROS2

Branch: ros2_jazzy
Commit: b83b9b67980b790c6481e75851c5956c80a63e9a

Group implementation and documentation:
https://github.com/siddarth09/vins-wait-for-it-mono

The Ceres compatibility patch and Northeastern calibration
were developed by my groupmate Siddarth Dayasagar and reused
for these independent experiments.

## Individual Contributions

- Reproduced the VINS-Mono implementation on ROS 2 Jazzy.
- Resolved Python interpreter compatibility during compilation.
- Converted the EuRoC ROS 1 recording to ROS 2.
- Independently evaluated the EuRoC benchmark.
- Developed MATLAB trajectory evaluation scripts.
- Implemented timestamp matching and SE(3) alignment.
- Calculated absolute and relative trajectory errors.
- Evaluated local VIO and pose-graph trajectory outputs.
- Processed the merged Northeastern recording at half speed
  using the baseline configuration.
- Evaluated tracking continuity and position discontinuities.
- Generated 14 MATLAB figures across both datasets.

## EuRoC Experimental Results

Dataset: MH_01_easy
Playback rate: 1.0x

| Metric | Local VIO | Pose graph |
|---|---:|---:|
| Estimated poses | 1828 | 1014 |
| Common evaluation poses | 1009 | 1009 |
| ATE RMSE (m) | 0.49172 | 0.10946 |
| Mean position error (m) | 0.43078 | 0.098748 |
| Maximum position error (m) | 1.1461 | 0.22969 |
| One-second RPE RMSE (m) | 0.048414 | 0.041107 |
| Matched path length (m) | 81.382 | 81.429 |

Reference matched path length: 79.469 m.

Pose-graph optimization reduced ATE RMSE by 77.74%.
Translational RPE RMSE decreased by approximately 15.09%.

Both trajectories were evaluated at common timestamps using
independent rigid-body SE(3) alignment without scale correction.

The comparison uses two outputs from the same loop-enabled
experiment, not separate loop-enabled and loop-disabled runs.

## Northeastern Experimental Results

Dataset: NUFR-M3F merged indoor recording
Playback rate: 0.5x
Configuration: Baseline, 10 Hz feature publishing rate

| Metric | Result |
|---|---:|
| Recording duration | 112.53 s |
| Camera images | 2250 |
| IMU measurements | 22507 |
| Local VIO poses | 1112 |
| Pose graph poses | 277 |
| Local trajectory duration | 111.10 s |
| Temporal coverage by span | 98.73% |
| Local output frequency | 10 Hz |
| Output gaps exceeding 0.2 s | 0 |
| Local estimated path length | 93.751 m |
| Mean estimated speed | 0.7208 m/s |
| Vertical position range | 0.30982 m |
| RMS local/graph separation | 0.019533 m |
| Maximum local/graph separation | 0.17272 m |
| Position jumps exceeding 1 m | 2 |
| Largest position jump | 1.18453 m |

This additional experiment complements the group's eight
previous Northeastern runs.

No external reference trajectory was available for this
recording. Consequently, trajectory separation is not
a measure of localization accuracy. ATE and RPE were not
calculated for the Northeastern dataset.

The exact building and floor remain unconfirmed.

## Repository Structure

- config/: EuRoC and Northeastern configurations
- patches/: ROS 2 Jazzy compatibility patch
- analysis/euroc/: EuRoC MATLAB analysis, metrics and figures
- analysis/nufr/: Northeastern analysis, metrics and figures
- results/: Estimated trajectory CSV files
- documentation/: Dataset metadata and recording information

## Reproducing the Implementation

Clone the ROS 2 port into a ROS 2 workspace and check out
the pinned commit listed above.

Apply patches/vins_jazzy_compatibility.patch using git apply.

Copy the configurations into config_pkg/config/euroc/ and
config_pkg/config/cam2_imu/ respectively.

Adjust output paths in the YAML configurations for the
local computer before running the estimator.

Install the dependencies and build the workspace using:

    CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
      --executor sequential \
      --cmake-args -DCMAKE_BUILD_TYPE=Release \
      -DPython3_EXECUTABLE=/usr/bin/python3

Follow the group implementation README for dependency
installation, launch commands and dataset preparation.

## Reproducing the MATLAB Analysis

The analysis scripts use paths relative to this project folder.

For EuRoC, obtain the reference trajectory from the pinned
ROS 2 port at:

    benchmark_publisher/config/MH_01_easy/data.csv

Save it as:

    analysis/euroc/groundtruth/MH_01_easy_groundtruth.csv

Run the following scripts in MATLAB:

    analysis/euroc/analyze_euroc.m
    analysis/nufr/analyze_nufr.m

Estimated trajectory inputs are included in results/.
Generated figures and numerical metrics are also included.

## Limitations

- Only one EuRoC benchmark sequence was evaluated.
- The additional Northeastern experiment was performed once.
- Northeastern ground truth was unavailable.
- Position continuity does not guarantee tracking accuracy.
- Accepted loop-closure events were not independently counted
  for these additional experiments.
- Processing latency was not measured.
- Playback speed and hardware differ between experiments.

## Dataset Availability

EuRoC:
https://projects.asl.ethz.ch/datasets/euroc-mav/

NUFR-M3F:
https://github.com/neufieldrobotics/NUFR-M3F

Large ROS bag files and generated ROS build directories
are excluded from this repository.
