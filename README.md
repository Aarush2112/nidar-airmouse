# NIDAR AirMouse

Autonomous LiDAR-based indoor mapping, SLAM, frontier exploration, and PX4 altitude-only flight test preparation on Raspberry Pi 5 running Ubuntu 24.04.5 ARM64 and ROS 2 Jazzy.

## Hardware

- **Companion Computer**: Raspberry Pi 5 (Ubuntu 24.04.5 ARM64, ROS 2 Jazzy)
- **LiDAR**: YDLIDAR X2 2D 360° scanning LiDAR (`/scan`, `laser_frame`)
- **Flight Controller**: Physical YARI FMU v6X.x running PX4 v1.17.0 via USB (`/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00`)
- **FCU Middleware**: MAVROS 2.16.0 (`ros-jazzy-mavros`, `ros-jazzy-mavros-msgs`)
- **Retired Perception**: Intel RealSense D455 depth camera and OpenVINS stereo VIO have been retired from the active architecture and archived under `archive/retired_depth_camera/`.

## Software Architecture

```mermaid
flowchart LR
    L["YDLIDAR X2 (/scan)"] --> ICP["RTAB-Map ICP Odometry (/odom_icp + TF odom -> base_link)"]
    ICP --> SLAM["SLAM Toolbox (/map + TF map -> odom)"]
    SLAM --> EXP["nidar_frontier_exploration (Frontier + A* + /cmd_vel)"]
    FCU["Physical YARI FMU v6X.x (PX4 v1.17.0)"] <--> MAV["MAVROS 2.16.0 (/mavros/*)"]
    MAV --> ALT["Physical Altitude-Only Controller (COMMAND_TRANSMISSION_ENABLED = False)"]
```

- **Perception & Odometry**: YDLIDAR X2 publishes `/scan`; RTAB-Map `icp_odometry` computes 2D LiDAR odometry (`/odom_icp`, `odom -> base_link` TF) using `base_link -> laser_frame` (`yaw = pi`).
- **2D SLAM**: `slam_toolbox` consumes `/scan` and `/odom_icp` to publish `/map` (`nav_msgs/OccupancyGrid`) and the `map -> odom` transform.
- **Exploration & Path Planning**: `nidar_frontier_exploration` identifies frontiers on `/map`, plans collision-free paths with 8-connected A*, and outputs `/cmd_vel` and visualization markers.
- **Flight Control (Separated & Safety-Locked)**:
  - **Physical Altitude-Only Controller** (`px4_flight_tests/src/physical_altitude_control.py`, `px4_flight_tests/scripts/physical_altitude_hold_controller.py`): Targets a 1 m / 60 s altitude-hold test using PX4 onboard altitude estimation and attitude/thrust target computation (`COMMAND_TRANSMISSION_ENABLED = False` hardcoded).
  - **SIH Simulation Controller** (`px4_flight_tests/src/`): Preserved separately for PX4 Software-in-the-Hill (SIH) testing.

## PX4 Flight Tests

Dedicated flight-test scripts, configs, unit tests, and verification reports live in `px4_flight_tests/`, keeping physical YARI altitude-only control isolated from SIH simulation code and from the LiDAR SLAM/exploration stack.

## LiDAR SLAM

- Driver: `ydlidar_ros2_driver` publishing `/scan` on `laser_frame`.
- Static TF: `base_link -> laser_frame` (`yaw = 3.14159265` rad).
- Odometry: `rtabmap_odom` (`icp_odometry`) publishing `/odom_icp` and `odom -> base_link`.
- Mapping: `slam_toolbox` (`async_slam_toolbox_node`) configured by `config/nidar_slam_icp_tabletop.yaml`, publishing `/map` and `map -> odom`.
- Launch scripts: `scripts/start_nidar_lidar_icp_slam.sh` and `scripts/start_nidar_lidar_icp_tabletop.sh`.

## Autonomous Frontier Exploration

- ROS 2 package: `ros2_ws/src/nidar_frontier_exploration` (`exploration_node`).
- Subscribes to `/map` (`nav_msgs/OccupancyGrid`) and TF (`map -> base_link`).
- Detects frontier clusters, selects targets, runs 8-connected A* with obstacle inflation, and publishes `/cmd_vel` (`geometry_msgs/Twist`) plus RViz markers.

## Startup Instructions

### LiDAR ICP Odometry + SLAM Toolbox
```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
./scripts/start_nidar_lidar_icp_tabletop.sh
```

### Frontier Exploration Node
```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run nidar_frontier_exploration exploration_node
```

### Physical YARI Altitude Controller Unit Tests (Offline)
```bash
source /opt/ros/jazzy/setup.bash
cd px4_flight_tests && python3 -m pytest tests/ -q
```

## Project Status

- **Implemented & Offline Tested**:
  - LiDAR-only SLAM (`ydlidar_ros2_driver` + `rtabmap_odom` + `slam_toolbox`) and `nidar_frontier_exploration` package.
  - Physical YARI 1 m / 60 s altitude-only controller (`px4_flight_tests/src/physical_altitude_control.py`) with fail-closed command gating, descent/touchdown handling, timer-stall protection, and `COMMAND_TRANSMISSION_ENABLED = False` (57 tests passing in `px4_flight_tests/tests/` as of STEP 36.50).
- **Bench & Telemetry Verified**:
  - CH5 mode switching and RC link bench verified.
  - STEP 36.46 telemetry-only integration with physical YARI FMU v6X.x via MAVROS 2.16.0 passed (FCU disarmed, propellers removed, zero setpoints transmitted).
- **Simulation Tested**:
  - SIH altitude-hold simulation controller preserved in `px4_flight_tests/`.
- **Not Yet Validated**:
  - Physical 1 m flight test has **not** been executed (`COMMAND_TRANSMISSION_ENABLED = False` remains locked).
  - Hover thrust (`MPC_THR_HOVER` / physical thrust characterization) is uncalibrated.
  - Horizontal position hold is unavailable (no VIO, optical flow, or GPS active).
  - LiDAR `/odom_icp` is not yet fused into PX4 EKF2.

## Repository Layout

- `config/` — Active SLAM Toolbox and LiDAR configuration (`nidar_slam_icp_tabletop.yaml`, etc.)
- `docs/` — Architecture, hardware, setup, and MAVROS/PX4 documentation
- `px4_flight_tests/` — Physical altitude-only controller, SIH simulation controller, configs, unit tests, and verification logs
- `ros2_ws/src/nidar_frontier_exploration/` — Frontier detection, A* planner, and exploration ROS 2 package
- `script/` — Active mission and utility scripts (`nidar_fc.sh`, `nidar_lawnmower_mission.py`, `nidar_square_mission.py`, `start_lidar_view.sh`)
- `scripts/` — LiDAR ICP odometry and SLAM startup scripts
- `archive/retired_depth_camera/` — Retired RealSense D455, OpenVINS, and stereo VIO scripts/docs (protected by `archive/COLCON_IGNORE`)

## Roadmap

1. Characterize physical YARI hover thrust safely and calibrate `MPC_THR_HOVER`.
2. Execute controlled physical 1 m / 60 s altitude-hold flight test once safety sign-off and transmission gating are explicitly approved.
3. Evaluate fusing `/odom_icp` (LiDAR odometry) into PX4 EKF2 for horizontal stabilization.
4. Integrate `nidar_frontier_exploration` `/cmd_vel` outputs with PX4 offboard velocity/position control for autonomous indoor exploration.
