# Hardware

| Component | Active Project Configuration |
| --- | --- |
| Companion computer | Raspberry Pi 5 |
| Operating system | Ubuntu 24.04.5 LTS (`aarch64` / ARM64) |
| Middleware | ROS 2 Jazzy |
| Primary perception sensor | YDLIDAR X2 (360° 2D LaserScan over CP2102 USB-to-UART) |
| Flight controller | Physical YARI FMU v6X.x running PX4 `v1.17.0` (`/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00`) |
| Companion-to-FCU interface | MAVROS `2.16.0` over USB serial (`115200` baud) |
| RC link & CH5 mode switch | 8-channel receiver (`RC_MAP_FLTMODE = 5`: LOW=`MANUAL`, MIDDLE=`OFFBOARD`, HIGH=`AUTO.LAND`; `RC_MAP_ARM_SW = 6`; `RC_MAP_KILL_SW = 0`) |
| Retired sensors | Intel RealSense D455 Depth Camera (retired from active design; historical configs/scripts in `archive/retired_depth_camera/`) |

## Mounting & Safety Notes
- Tabletop LiDAR TF uses `base_link -> laser_frame` with `yaw = pi` radians (`inverted:=true`, `reversion:=false`). Drone mounting geometry in `config/nidar_lidar_mount.yaml` requires physical verification before flight.
- Physical YARI has no hardware RC kill switch mapped (`RC_MAP_KILL_SW = 0`, `CBRK_FLIGHTTERM = 121212`) and `hover_thrust_calibrated = false`.
