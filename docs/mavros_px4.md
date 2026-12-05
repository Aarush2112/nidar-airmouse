# MAVROS and PX4

## Physical YARI FMU v6X.x Status
- **Firmware:** PX4 `v1.17.0` (`SYS_AUTOSTART = 4014`, `board_version = 1234`), verified read-only over USB (`/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00`).
- **MAVROS:** `ros-jazzy-mavros` `2.16.0` verified in 60-second telemetry-only integration (`STEP 36.46`): `/mavros/local_position/pose` (`30.02 Hz`), `/mavros/local_position/velocity_local` (`30.00 Hz`), `/mavros/extended_state` (`5.00 Hz`), `/mavros/state` (`1.05 Hz`), `/mavros/estimator_status` (`1.00 Hz`), `/mavros/battery` (`0.50 Hz`).
- **Estimator state indoors:** `ESTIMATOR_STATUS.flags = 165` (`ATTITUDE`, `POS_VERT_ABS`, `VELOCITY_VERT`, `CONST_POS_MODE` valid; `POS_HORIZ_REL = 0`, `VELOCITY_HORIZ = 0`).
- **External vision:** `EKF2_EV_CTRL = 0` (external-vision fusion disabled). LiDAR SLAM (`/odom_icp`) is **not** currently fused into PX4 EKF2, so horizontal position hold is unavailable.
- **RC & Failsafes:** CH5 (`RC_MAP_FLTMODE = 5`) selects `MANUAL` (LOW) / `OFFBOARD` (MIDDLE) / `AUTO.LAND` (HIGH). `COM_RC_OVERRIDE = 1` disables stick override in `OFFBOARD`. `NAV_RCL_ACT = 3` (`0.5 s`) and `COM_OBL_RC_ACT = 4` (`1.0 s`) command `AUTO.LAND`, which falls back to unpositioned `DESCEND` indoors without `xy_valid`.

## Physical 1 m Altitude-Only Controller
- **Files:** `px4_flight_tests/config/physical_altitude_hold_60s.json`, `px4_flight_tests/src/physical_altitude_control.py`, `px4_flight_tests/scripts/physical_altitude_hold_controller.py`.
- **Safety lock:** `COMMAND_TRANSMISSION_ENABLED = False` (hardcoded, non-configurable). No `SET_ATTITUDE_TARGET`, arming, or motor commands are transmitted.
- **Historical note:** Camera-based V3 preview bridge (`nidar_bridge_v3.py`) has been retired to `archive/retired_depth_camera/script/`.
