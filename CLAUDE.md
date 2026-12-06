# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Super-LIO (RA-L 2026, "Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System With a Compact
Mapping Strategy"). A filter-based (iterated error-state Kalman filter) LiDAR-inertial odometry whose map
is **OctVox**: a Robin-Hood hash of voxels, each split into 2x2x2 subvoxels that store only an
incrementally averaged representative point (density cap of 8 points per voxel). Correspondences come
from **HKNN**, a K-nearest-neighbour search over a precomputed list of subvoxel groups ordered by
distance, with early termination. This checkout is the `ros2` branch (ROS 2 Humble/Iron/Jazzy, C++20);
a ROS 1 Noetic version lives on the upstream `ros1` branch.

## Layout

```
src/basic/       ament package `basic`: shared lib (Manifold SO3/SE3, glog init, ring buffer,
                 point-type aliases incl. ouster_ros::Point, hesai_ros::Point, velodyne points)
src/super_lio/   ament package `super_lio`
  include/OctVoxMap/OctVoxMap.hpp      OctVox hash map (+ tsl robin_map), HKNN_list60_gem.h traversal list
  include/lio/ESKF.h, src/lio/ESKF.cpp iterated ESKF
  src/lio/super_lio.cpp                SuperLIO::process(): sync -> Propagation_Undistort -> DownSample
                                       -> Observe (HKNN + point-to-plane IEKF update) -> UpdateMap
  src/lio/super_lio_reloc.cpp          relocalization on a saved map (TBB)
  src/ros/ROSWrapper.cpp               all ROS I/O + parameters (lio.* namespace); lidar parsers by
                                       lio.sensor.lidar_type (LIVOX CustomMsg, Velodyne, NCLT, Hesai, Ouster ...)
  src/apps/super_lio_node.cpp          node; a 2 ms wall timer calls lio->process(); on SIGINT prints
                                       per-module mean times if lio.eva.timer is true
  config/*.yaml, launch/*.py           one pair per dataset (NTU, NCLT, M2DGR, MCD_ATH, r3live, hesai, mid360)
```

Outputs: `/lio/odom` (nav_msgs/Odometry, IMU body pose in `world`), `/lio/path`, `/lio/cloud_world`, tf.
Depends on `livox_ros_driver2` messages even for non-Livox sensors.

## Build / run (native)

```bash
sudo apt install libgoogle-glog-dev libtbb-dev ros-$ROS_DISTRO-pcl-ros
# + livox_ros_driver2 in the workspace (docker/livox_ros_driver2 is a message-only stand-in)
colcon build && source install/setup.bash
ros2 launch super_lio NTU.py rviz:=false      # then: ros2 bag play <ntu_viral_ros2_bag>
```

## Docker (replication)

Files added for the replication (upstream files untouched): `Dockerfile`, `docker/`.

- `Dockerfile` — `ros:humble` + glog/TBB/PCL, colcon workspace `/ws` with `basic`, `super_lio`,
  `docker/livox_ros_driver2` (msg-only stub) and FAST-LIO2 (`hku-mars/FAST_LIO` ROS2 branch, pinned
  commit, tarball) as baseline. Build is capped at 3 compile jobs.
- `docker/fetch_ntu.sh <seq>...` — downloads NTU VIRAL sequences (4.5 GB zips, official Hugging Face
  mirror `Yuan-Shenghai/NTU-VIRAL-DATASET`, no account) + Leica ground truth, converts
  `/os1_cloud_node1/points` + `/imu/imu` to a ROS 2 bag `/data/<seq>/<seq>_ros2` with `rosbags-convert`.
- `docker/run_demo.sh <seq> <rate> <methods>` (default CMD: `eee_01 5 superlio,fastlio`) — per method:
  start node, record odometry (`docker/record_odom.py`) to TUM, sample RSS, `ros2 bag play --rate`,
  SIGINT, then `docker/eval_ate.py` (prism lever arm, 0.1 s association, Umeyama SE3 alignment).
  Prints per-scan time, peak RSS, ATE and `[demo] RESULT: PASS|FAIL`; results in `/data/results/<seq>/`.
- `docker/fastlio_ntu.yaml` — FAST-LIO2 config with the paper's shared settings (4 iterations,
  downsample 3, 0.5 m voxels) and the NTU extrinsic.
- `docker/fastdds.xml` — 8 MB SHM segment so ~0.8 MB Ouster scans are not dropped inside the container.

```bash
docker build -t osrr/liansheng-wang__super-lio:demo .
docker run --rm -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo /superlio/docker/fetch_ntu.sh eee_01
docker run --rm --name osrr_superlio -e ROS_DOMAIN_ID=265 -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/liansheng-wang__super-lio:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/liansheng-wang__super-lio:demo osrr/liansheng-wang__super-lio:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
