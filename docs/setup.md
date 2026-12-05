# Setup

Target host: Raspberry Pi 5 running **Ubuntu 24.04.5 LTS (ARM64)** and **ROS 2 Jazzy**.

## Active Dependencies

- **ROS 2 Jazzy & LiDAR / SLAM:** `ros-jazzy-desktop`, `ros-jazzy-rtabmap-odom`, `ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-map-server`, `ros-jazzy-tf2-ros`, `ydlidar_ros2_driver` (in `ros2_ws/src/`), `nidar_frontier_exploration` (in `ros2_ws/src/`).
- **PX4 / MAVROS:** `ros-jazzy-mavros` (`2.16.0`), `ros-jazzy-mavros-msgs`, GeographicLib datasets (`/usr/share/GeographicLib/`), and `ninja-build` (for SITL checks).
- **Python / Testing:** `python3-pytest`, `python3-yaml`, and `pymavlink` (in `/home/drone/recovered-isro/nidar-mavlink-venv/bin/python3` for read-only FCU inspection).
- **Serial Permissions:** User `drone` must belong to the `dialout` group for `/dev/ttyACM0` (YARI) and `/dev/ttyUSB*` (YDLIDAR X2).

Depth Camera packages (`realsense2_camera`, `rtabmap_sync`, `stereo_image_proc`, `open_vins`) are **no longer required** by the active architecture.

## Building Active ROS 2 Packages

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/Documents/NIDAR AirMouse/ros2_ws"
colcon build --packages-select ydlidar_ros2_driver nidar_frontier_exploration
```

(`archive/` contains `COLCON_IGNORE`, so retired `open_vins` source is never built.)

## Offline Validation

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/Documents/NIDAR AirMouse/px4_flight_tests"
python3 -m pytest tests/ -q
```
