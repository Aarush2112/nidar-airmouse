# Hardware

| Component | Active Project Configuration |
| --- | --- |
| Companion computer | Raspberry Pi 5 |
| Operating system | Ubuntu 24.04.5 LTS (`aarch64` / ARM64) |
| Middleware | ROS 2 Jazzy |
| Primary perception sensor | YDLIDAR X2 (360° 2D LaserScan over CP2102 USB-to-UART) |
| Flight controller | Physical YARI FMU v6X.x running PX4 `v1.17.0` (`/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00`) |
| Companion-to-FCU interface | MAVROS `2.16.0` over USB serial (`115200` baud) |
| Motors | 4 × T-Motor MN3110 700KV (3S–6S LiPo, 21 A cont. 180 s / 466 W each; [MN3110 Spec](https://store.tmotor.com/product/mn3110-motor-navigator-type.html)) |
| ESCs | 4 × 30A ESCs (manufacturer/model & 6S rating **NOT VERIFIED**) |
| Power distribution (PDB) | 3S–6S PDB, XT60 in / 6× XT30 out (likely SwiftWing PDB-02-XT60-6XT30, ~60 A typical XT60 input, no integrated BEC; [PDB Datasheet](https://swiftwingtech.io/downloads/datasheets/swiftwing-pdb-02-xt60-6xt30-power-distribution-board-datasheet-v1-2.pdf)) |
| Battery | 6S `5200 mAh` LiPo (`BAT1_N_CELLS=6`, `23.525 V` observed; pack model/C-rating **NOT VERIFIED**) |
| Power module, BEC & propellers | External power module, 5V/BEC regulators, and propeller specs **NOT VERIFIED** |
| RC link & CH5 mode switch | 8-channel receiver (`RC_MAP_FLTMODE = 5`: LOW=`MANUAL`, MIDDLE=`OFFBOARD`, HIGH=`AUTO.LAND`; `RC_MAP_ARM_SW = 6`; `RC_MAP_KILL_SW = 0`) |
| Retired sensors | Intel RealSense D455 Depth Camera (retired from active design; historical configs/scripts in `archive/retired_depth_camera/`) |

## Mounting & Safety Notes
- **Power Distribution Audit**: Combined 4-motor continuous rating is `84 A` (`4 × 21 A`), exceeding the PDB's `~60 A` typical XT60 input rating. Supervised hover current must be logged before high-throttle maneuvers, and ESC/PDB/BEC 6S (`25.2 V`) compatibility remains incomplete until ESC model, power module, BEC, and propeller specs are verified.
- Tabletop LiDAR TF uses `base_link -> laser_frame` with `yaw = pi` radians (`inverted:=true`, `reversion:=false`). Drone mounting geometry in `config/nidar_lidar_mount.yaml` requires physical verification before flight.
- Physical YARI has no hardware RC kill switch mapped (`RC_MAP_KILL_SW = 0`, `CBRK_FLIGHTTERM = 121212`) and `hover_thrust_calibrated = false`.
