# Architecture

NIDAR AirMouse uses a **LiDAR-only** perception and mapping pipeline paired with an **altitude-only** physical PX4 supervision controller. Depth Camera (RealSense D455) and camera-based VIO/OpenVINS components are retired to `archive/retired_depth_camera/`.

## LiDAR Perception, Odometry, SLAM & Exploration

```text
YDLIDAR X2 (/scan, laser_frame)
  └─► static TF (base_link -> laser_frame, yaw = pi rad)
  └─► RTAB-Map ICP Odometry (/odom_icp, odom -> base_link TF)
        └─► SLAM Toolbox (/map, map -> odom TF)
              └─► nidar_frontier_exploration (frontier_detector -> frontier_safety -> goal_ranker/selector -> A* path planner -> exploration_node)
```

- **Driver:** `ydlidar_ros2_driver` publishes 2D `LaserScan` on `/scan` (`inverted:=true`, `reversion:=false`, `7 Hz`, `8 m` max range).
- **Odometry & Mapping:** `rtabmap_odom/icp_odometry` publishes `/odom_icp` and `odom -> base_link` TF; `slam_toolbox` (`async_slam_toolbox_node`) publishes `/map` and `map -> odom` TF.
- **Exploration & Planning:** `nidar_frontier_exploration` detects frontiers, filters free-space clearance, ranks/selects goals, and computes A* paths on saved/live occupancy grids. Live closed-loop autonomous flight integration with PX4 is **not yet validated**.

## Physical Flight-Controller Architecture (Altitude-Only)

- **Flight Controller:** Physical YARI FMU v6X.x running PX4 `v1.17.0`, connected over USB (`/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00:115200`) via MAVROS `2.16.0` (`ROS_DOMAIN_ID = 0`).
- **Controller:** `px4_flight_tests/scripts/physical_altitude_hold_controller.py` and `px4_flight_tests/src/physical_altitude_control.py` implement a 30 Hz altitude-only `OFFBOARD` (`SET_ATTITUDE_TARGET`) architecture using PX4's onboard attitude (`mc_att_control`) and vertical (`pos_vert_abs` / `velocity_vert`) estimates.
- **Safety Lock:** `COMMAND_TRANSMISSION_ENABLED = False` is hardcoded; no setpoints are transmitted. LiDAR SLAM (`/odom_icp`) is **not** fused into PX4 EKF2 (`EKF2_EV_CTRL = 0`).
