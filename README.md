# NIDAR AirMouse

Autonomous GPS-denied indoor drone platform combining **Autonomous Flight V1** (RC-triggered 1.0 m barometer-backed altitude mission) with a deferred **LiDAR-only SLAM and frontier exploration** stack on Raspberry Pi 5 (Ubuntu 24.04.5 ARM64, ROS 2 Jazzy).

## Hardware Stack

| Component | Hardware / Interface | Status |
|---|---|---|
| **Companion Computer** | Raspberry Pi 5 (Ubuntu 24.04.5 ARM64, ROS 2 Jazzy) | Active |
| **Flight Controller** | YARI FMU v6X.x (`PX4 v1.17.0`, `SYS_AUTOSTART=4014` Quadrotor X) | Active (bench/telemetry verified) |
| **FCU Middleware** | MAVROS `2.16.0` over USB (`/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00`) | Active |
| **RC Link** | FlySky FS-i6 TX/RX (`RC_CHAN_CNT=8`, `RSSI=40`) | Active (CH5 verified disarmed) |
| **Altitude Sensor** | Onboard FC Barometer (`EKF2_HGT_REF=1`) | Active (V1 vertical EKF) |
| **Power System** | 6S `5200 mAh` LiPo (`25.2 V` full, `22.2 V` resting empty, `21.6 V` loaded min, `BAT1_N_CELLS=6`, `BAT1_SOURCE=0`) | Active (`23.525 V` observed; pack C-rating & under-load sag pending) |
| **Propulsion & PDB** | 4 × T-Motor MN3110 700KV (3S–6S, 21 A cont. / 466 W each); 4 × 30A ESCs; 3S–6S PDB (~60 A XT60 in, likely SwiftWing PDB-02-XT60-6XT30, no BEC) | Motors/PDB 6S-voltage rated; PDB `60 A` < `84 A` combined motor rating; ESC/BEC/PM/prop 6S specs pending |
| **2D LiDAR** | YDLIDAR X2 360° (`/scan`, `laser_frame`) | Deferred for V1 (tabletop SLAM only; unmounted on drone) |
| **1D LiDAR** | TF02-Pro | Deferred (not integrated in V1) |
| **Depth Camera / VIO** | Intel RealSense D455 & OpenVINS | Retired (`archive/retired_depth_camera/`) |

## System & Communication Architecture

```mermaid
flowchart LR
    subgraph Active_Verified["Active / Bench-Verified (Physical Locked)"]
        RC["FlySky FS-i6 RC (CH5 Mode, CH6 Arm)"] -->|"RC_CHANNELS"| FCU["YARI FMU v6X.x (PX4 v1.17.0 + Baro EKF2)"]
        FCU <-->|"MAVLink / USB (ROS_DOMAIN_ID=0)"| MAV["MAVROS 2.16.0"]
        MAV -->|"/mavros/state, pose, vel, estimator, battery, rc/in, extended_state"| V1["Autonomous Flight V1 Supervisor (COMMAND_TRANSMISSION_ENABLED=False)"]
        V1 -.->|"/nidar/v1_mission_status (optional)"| GCS["NIDAR GCS Telemetry"]
    end

    subgraph SITL_Validated["Simulation-Validated (Isolated ROS_DOMAIN_ID=76)"]
        SIH["PX4 v1.17.0 SIH SITL (sihsim_quadx)"] <-->|"UDP 14540@14580"| SMAV["MAVROS SITL"]
        SMAV <-->|"SET_ATTITUDE_TARGET (type_mask=7)"| SRUN["sitl_v1_mission_runner.py"]
    end

    subgraph Deferred_Stack["Deferred / Tabletop Only"]
        LID["YDLIDAR X2 (/scan)"] --> ICP["RTAB-Map ICP (/odom_icp)"] --> SLAM["SLAM Toolbox (/map)"] --> EXP["nidar_frontier_exploration (/cmd_vel)"]
    end
```

- **Physical vs. SITL Isolation**: Physical controllers (`px4_flight_tests/src/physical_altitude_control.py`, `autonomous_flight_v1.py`) enforce a hardcoded `COMMAND_TRANSMISSION_ENABLED = False` lock, create zero MAVROS setpoint publishers, and reject `127.0.0.1:14540` / `ROS_DOMAIN_ID=76`. Isolated SITL testing runs exclusively via `px4_flight_tests/scripts/sitl_v1_mission_runner.py` in `ROS_DOMAIN_ID=76` using `px4_flight_tests/config/sitl_baro_altitude_hold_10s.json`.

## Autonomous Flight V1 Mission & Control Architecture

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> READY: Estimator/Battery/RC OK + MANUAL seen + z_origin captured
    READY --> AUTO_REQUESTED: Armed + deliberate MANUAL -> AUTO (CH5)
    AUTO_REQUESTED --> TAKEOFF: OFFBOARD active + stream ready
    TAKEOFF --> STABILIZE: |z_rel - 1.0m| <= 0.20m
    STABILIZE --> HOVER: |vz| <= 0.15m/s for 0.5s
    HOVER --> LAND: 10.0s continuous hover
    LAND --> COMPLETE: ON_GROUND (landed_state=1) + PX4 disarm
    READY --> ABORT: Baro drift > guard
    AUTO_REQUESTED --> ABORT: Takeover / timeout / disarm
    TAKEOFF --> ABORT: Fault / envelope / mode change
    STABILIZE --> ABORT: Fault / stabilize timeout
    HOVER --> ABORT: Tolerance > ±0.20m / fault
    LAND --> ABORT: Fault / ceiling / timeout
```

- **Control Interface**: PX4 `OFFBOARD` attitude + collective thrust (`/mavros/setpoint_raw/attitude` -> `SET_ATTITUDE_TARGET`, `type_mask=7` ignoring body rates, level quaternion + barometer-backed vertical PID thrust). Native `AUTO.MISSION` is not used because indoor horizontal position (`POS_HORIZ_REL`) is invalid without GPS/VIO/LiDAR.
- **RC Channel Configuration (V1)**:
  - `CH1–CH4`: Standard flight controls (Roll, Pitch, Throttle, Yaw; **note**: CH4 rests at `1549–1551 us` vs `RC4_TRIM=1534`, requiring recalibration before flight).
  - `CH5` (`RC_MAP_FLTMODE=5`): `MANUAL` (`1000–1001 us`) / `AUTO` (`OFFBOARD`, `1500–1501 us`) / `LAND` (`AUTO.LAND`, `2000–2001 us`).
  - `CH6` (`RC_MAP_ARM_SW=6`): `ARM` / `DISARM` (manual arming only).
  - `CH7–CH8`: Unused (`RC_MAP_KILL_SW=0`, `CBRK_FLIGHTTERM=121212` unchanged).
- **Safety & Anti-Repeat**: Prevents takeoff if started with CH5 already in `AUTO`, rejects `AUTO` while disarmed, requires `STABILIZE` before starting the 10 s hover timer, confirms touchdown via PX4 `LANDED_STATE_ON_GROUND` + PX4-managed disarm (`COM_DISARM_LAND=2.0 s`), and locks `COMPLETE` against automatic repetition.

## PX4 Flight Tests

Dedicated flight-test scripts, configs, unit tests, and verification logs live in `px4_flight_tests/`:
- `src/physical_altitude_control.py` & `scripts/physical_altitude_hold_controller.py`: Locked physical altitude-only controller (`COMMAND_TRANSMISSION_ENABLED = False`).
- `src/autonomous_flight_v1.py` & `scripts/autonomous_flight_v1_node.py`: Autonomous Flight V1 state machine, RC CH5 trigger, and barometer-only telemetry/simulation runner (`config/baro_altitude_hold_10s.json`).
- `scripts/sitl_v1_mission_runner.py` & `config/sitl_baro_altitude_hold_10s.json`: Isolated PX4 v1.17.0 SIH SITL runner (`ROS_DOMAIN_ID=76`).
- `src/position_hold_3d.py` & `scripts/position_hold_3d_node.py`: Separate offline 3D position-hold controller (`COMMAND_TRANSMISSION_ENABLED = False`).

## Simulation & Flight Validation

> [!NOTE]
> All autonomous flight results below were recorded in **PX4 v1.17.0 SIH SITL (`sihsim_quadx`, `ROS_DOMAIN_ID=76`)** or offline tests — **not** physical autonomous flight.

### Automated Testing
- `px4_flight_tests/tests/`: **`109 passed`** (`0` failed, `0` skipped) covering V1 state machine, RC trigger, hover timing, touchdown/disarm, failsafes, 6S battery protection, hover-characterization filtering (`ch3_norm` vs PX4 collective thrust), hardware-connected dry-run checks, physical safety locks, props-off bench arm/disarm preflight gates, and 3D position-hold logic.
- `py_compile` & `git diff --check`: **PASS**.

### Nominal PX4 SIH SITL Mission Results (Three Consecutive Runs)

| Mission | Target Altitude | Peak Altitude | Hover Duration | Landing | Disarm | Final State |
|---|---:|---:|---:|---|---|---|
| Mission 1 (`sitl_v1_mission_20261227_183028`) | 1.0 m | 1.1151 m | 10.005 s | PASS (`landed_state=1`) | PASS (`armed=False`) | `COMPLETE` |
| Mission 2 (`sitl_v1_mission_20261227_183114`) | 1.0 m | 1.1195 m | 10.016 s | PASS (`landed_state=1`) | PASS (`armed=False`) | `COMPLETE` |
| Mission 3 (`sitl_v1_mission_20261227_183200`) | 1.0 m | 1.1426 m | 10.011 s | PASS (`landed_state=1`) | PASS (`armed=False`) | `COMPLETE` |

Average peak altitude: `1.126 m`; average hover duration: `10.011 s`; confirmed touchdown and PX4-managed disarming in all three runs.

### GPS-Denied & Failsafe Validation (PX4 SIH SITL)

| Scenario | Peak Alt | Hover | Final State | Outcome & Observations |
|---|---:|---:|---|---|
| **GPS-Denied Mission (`EKF2_GPS_CTRL=0`)** | 1.123 m | 10.011 s | `COMPLETE` | `PASS` — Completed takeoff, 10 s hover, `AUTO.LAND`, touchdown (`z_rel=-0.166 m` baro drift), and PX4 disarm. |
| **CH5 Pilot Takeover (`MANUAL`)** | 1.1639 m | 0.0 s | `ABORT` | `PASS` — Immediate `pilot_rc_takeover:MANUAL`; PX4 exited `OFFBOARD` -> `MANUAL`. |
| **OFFBOARD Communication Loss** | 1.1186 m | 2.643 s | `ABORT` | `PASS` (YARI-mirrored `COM_OBL_RC_ACT=4`, `EKF2_GPS_CTRL=0`) — PX4 transitioned `OFFBOARD -> AUTO.LAND`, touched down (`landed_state=1`), and auto-disarmed (`armed=False`). |
| **Estimator / Sensor / Restart Faults** | — | — | `ABORT` | Verified in `test_autonomous_flight_v1.py` (stale telemetry, invalid estimator, `dt_s` stall, startup-in-`AUTO`, non-repeat `COMPLETE`). |

![PX4 SIH SITL Nominal Missions](docs/assets/sitl_v1_nominal_missions.png)
![PX4 SIH SITL GPS-Denied and Failsafe Scenarios](docs/assets/sitl_v1_gps_denied_and_failsafe.png)

## LiDAR SLAM (Deferred for V1)

- Driver: `ydlidar_ros2_driver` publishing `/scan` on `laser_frame` (not mounted on airframe; `config/nidar_lidar_mount.yaml` has `measured: false`).
- Odometry & Mapping: `rtabmap_odom` (`icp_odometry` -> `/odom_icp`) + `slam_toolbox` (`config/nidar_slam_icp_tabletop.yaml` -> `/map`), launched via `scripts/start_nidar_lidar_icp_tabletop.sh`.

## Autonomous Frontier Exploration (Deferred for V1)

- ROS 2 package: `ros2_ws/src/nidar_frontier_exploration` (`exploration_node`), computing frontier targets and 8-connected A* paths on `/map` and publishing `/cmd_vel` (`5 passed` in `test_exploration_planner.py`).
- Competition mission grid (`scripts/competition_mission_grid.py`): independent `15×15` (`1.0 m`) arena grid with world-to-grid transforms, BFS frontier & return-to-entry planning, survivor tagging, semantic ASCII rendering, and Rulebook 2.1 scoring (`tests/test_competition_mission.py`, offline verified).

## OBSBOT Meet SE Perception & GCS Bridge (Observation-Only)

- **Hardware & Native MJPEG Capture (`scripts/obsbot_v4l2_pub.py`)**: OBSBOT Meet SE (`3564:fefe`), persistent path `/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0`, V4L2 focus/zoom/pan/tilt locked. Default `use_native_mjpeg:=true` reads hardware MJPEG (`CAP_PROP_CONVERT_RGB=0`) at `30.0 FPS` (`5.9–6.0%` CPU vs `79.2%` CPU for `usb_cam` RGB decode+re-encode; `use_native_mjpeg:=false` falls back to `usb_cam`).
- **Low-Latency GCS Streaming & Perception (`scripts/obsbot_gcs_bridge.py`, `scripts/obsbot_perception.py`)**: `KEEP_LAST(1)` `BEST_EFFORT` QoS, non-blocking ROS callback, `IMREAD_REDUCED_COLOR_2`/`_4` libjpeg-turbo SIMD decode, OpenBLAS matmul Mahalanobis + cached LAB features, `cv2.setNumThreads(1)`, decoupled `5.0 Hz` perception worker thread with on-demand diagnostics/rendering, `TCP_NODELAY` latest-frame-only MJPEG push (`640×360 @ q=65` default), vectorized edge+color segmentation without full-frame `undistort()`, and flanked-gap doorway detection. Live verified with native MJPEG: **`68.0%` total CPU (`17.0%` of 4-core Pi)** with active viewer (`30.0 FPS`, `12 ms` `frame_age_s`, `46.3 ms` proc, `15.02 FPS` / `1.69 Mbps`) and **`60.2%` total CPU (`15.1%` of 4-core Pi)** in passthrough/headless mode (`30.04 FPS`, `7 ms` `frame_age_s`, `34.55 ms` proc).
- **Human/Survivor Detection (`scripts/obsbot_human_detector.py`, `models/yolox_nano.onnx`)**: Independent ROS 2 consumer subscribing to `/obsbot/image_raw/compressed` (`BEST_EFFORT`, `KEEP_LAST(1)`, latest-frame-only, `cv2.IMREAD_REDUCED_COLOR_2` SIMD decode, `cv2.setNumThreads(1)`), running `YOLOX-Nano` (3.5 MB FP32 ONNX via system OpenCV 4.6.0 `cv2.dnn` with zero extra pip/venv dependencies; `183.4 ms` @ 1 thread / `127.3 ms` @ 2 threads on Pi 5, `189 MB` RSS). Publishes JSON detections to `/obsbot/survivor_detections`; `obsbot_gcs_bridge.py` renders green bounding boxes + confidence scores on `boundaries`/`combined` views and exposes `survivor_detections` on `/camera/perception/status`. Live simultaneous benchmark (native MJPEG `30.0 FPS` + raw stream `16.09 FPS` / `1.84 Mbps` + `5 Hz` wall perception + `3 Hz` human detection): `146.1%` single-core (`36.5%` of 4-core Pi 5 CPU), `frame_age_s = 2.0 ms`.
- **Tests**: `tests/test_obsbot_vision.py`, `tests/test_obsbot_perception.py`, `tests/test_competition_mission.py`, & `tests/test_mission_planners.py` (`17 passed`).
- **ROS 2 & GCS**:
  - `launch/obsbot_camera.launch.py` launches `usb_cam_node_exe` (`/obsbot/*`), `scripts/obsbot_health_monitor.py` (`/obsbot/health`), and `scripts/obsbot_gcs_bridge.py` (`http://0.0.0.0:8081/camera/{status,frame,video}` for `air-mouse-gcs`).
  - `scripts/obsbot_camnav_observer.py` (observation-only, `5 Hz` compressed): CamNav-style floor-plane projection & virtual wall scan consistency (`/obsbot/vision_consistency`); never feeds PX4 or active flight control.
  - Calibration & recording: `scripts/calibrate_obsbot_intrinsics.py` (`calibration/obsbot_meet_se_720p.yaml` physically calibrated: `22` views, `fx=934.21`, `fy=932.80`, `train_rms=0.2434 px`, `val_rms=0.3645 px`), `config/nidar_camera_mount.yaml` (`measured: false`, TF2 gated), `scripts/record_obsbot_lidar_bag.sh`, `scripts/compare_obsbot_lidar_bag.py`, `scripts/benchmark_obsbot_accuracy.py`.
  - Physical Wall-Distance Benchmark (`105` frames across `1.00–1.50 m`, `h=0.76 m`, `pitch=-21.07°`): `100%` frontal detection (`105/105`), **`MAE = 9.52 cm`**, **`RMSE = 11.09 cm`**, **`Median = 8.70 cm`**, **`P95 = 18.40 cm`**, **`Bias = -8.34 cm`**. See [obsbot_accuracy_plots.png](docs/assets/obsbot_accuracy_plots.png) and [obsbot_benchmark_1_35m_pitch_verified_combined.jpg](docs/assets/obsbot_benchmark_1_35m_pitch_verified_combined.jpg).

```bash
# Launch OBSBOT Meet SE + health monitor + low-latency NIDAR-GCS dashboard (ROS_DOMAIN_ID=0)
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=0
ros2 launch "/home/drone/Documents/NIDAR AirMouse/launch/obsbot_camera.launch.py" bench_height_m:=0.76 bench_pitch_deg:=-21.07 launch_human_detector:=true
# View from Mac: http://<PI_IP>:8081/ (raw MJPEG: /camera/video)

# Run observation-only CamNav-style virtual scan & LiDAR consistency observer
python3 scripts/obsbot_camnav_observer.py --height-m 1.0
```

## Startup Instructions

### Run V1 Unit Tests & Synthetic Simulation (Offline)
```bash
source /opt/ros/jazzy/setup.bash
cd px4_flight_tests && python3 -m pytest tests/ -q
python3 scripts/autonomous_flight_v1_node.py --mode simulation
```

### Run V1 Telemetry-Only Check on Disarmed Physical YARI (`ROS_DOMAIN_ID=0`)
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros px4.launch fcu_url:=/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00:115200
python3 px4_flight_tests/scripts/autonomous_flight_v1_node.py --mode telemetry-only --duration 15.0
```

### Run Hardware-Connected Props-Off Autonomous Mission Dry Run (`ROS_DOMAIN_ID=0`)
Connects read-only to the disarmed physical YARI FCU (`COMMAND_TRANSMISSION_ENABLED=False`, `hover_thrust_calibrated=false`), verifies live barometer/estimator/battery/RC telemetry, and validates the `1.0 m / 10 s` state machine, landing, cancellation, and restart prevention using a simulated 1D actuator plant (add `--wait-for-ch5` to trigger with the physical CH5 switch):
```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=0
python3 px4_flight_tests/scripts/autonomous_flight_v1_node.py --mode hardware-dry-run
```

### Run Supervised Props-Off Physical 3 s Arm/Disarm Bench Test (`ROS_DOMAIN_ID=0`)
Prerequisites: **all propellers removed**, aircraft secured, QGC connected (`gcs_url:=udp://@<MAC_IP>:14550`), `MANUAL` mode, `ON_GROUND`, 6S battery `[21.6, 25.5] V`, `COMMAND_TRANSMISSION_ENABLED=False` (sends no throttle, takeoff, or flight setpoints):
```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=0
python3 px4_flight_tests/scripts/physical_bench_arm_disarm.py --confirm-props-off-and-secured --hold-s 3.0
```

### Run Telemetry-Only Hover Characterization Workflow (`ROS_DOMAIN_ID=0`)
Start MAVROS with QGC forwarding to Mac (`10.7.18.6:14550`), record 20 Hz telemetry during an operator-supervised `MANUAL` hover, inspect the generated `hover_char_*.json` log, and stop processes cleanly:
```bash
# 1. Start MAVROS with QGC forwarding (Terminal 1)
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=0
ros2 launch mavros px4.launch fcu_url:=/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00:115200 gcs_url:=udp://@10.7.18.6:14550

# 2. Record telemetry-only hover characterization (Terminal 2)
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=0
python3 px4_flight_tests/scripts/hover_characterization_logger.py --duration 30.0

# 3. Locate and analyze the latest characterization log
ls -lt px4_flight_tests/logs/hover_char_*.json | head -n 1
python3 px4_flight_tests/scripts/analyze_v1_mission_log.py px4_flight_tests/logs/hover_char_<TIMESTAMP>.json

# 4. Stop running MAVROS / logger processes
./px4_flight_tests/scripts/stop_v1_mission.sh
```

## Known Limitations & Physical Flight Blockers

Physical autonomous flight remains **NO-GO** (`COMMAND_TRANSMISSION_ENABLED = False`) due to:
1. **Hover-thrust & propulsion 6S verification**: `hover_thrust_reference = 0.50` (`hover_thrust_calibrated = false`), under-load 6S battery sag is unmeasured, PDB `~60 A` typical XT60 input is below combined `84 A` 4-motor continuous rating (`4 × 21 A`), and 30A ESC / BEC / power-module / propeller 6S ratings are not yet verified. See [docs/hardware.md](docs/hardware.md).
2. **CH4 yaw trim offset**: CH4 rests at `1549–1551 us` vs `RC4_TRIM = 1534` (requires RC recalibration before flight).
3. **No horizontal position hold**: Barometer-only flight indoors (`POS_HORIZ_REL = 0`, `CONST_POS_MODE = 1`) will drift laterally; `AUTO.LAND` falls back to unpositioned `DESCEND` (`0.7 m/s`). Requires a netted/tethered indoor containment area.
4. **No dedicated kill switch**: `RC_MAP_KILL_SW = 0` (`CBRK_FLIGHTTERM = 121212`); emergency recovery relies on CH5 `MANUAL` / `AUTO.LAND` and CH6 `DISARM` after landing.

See [docs/physical_1m_altitude_test_readiness.md](docs/physical_1m_altitude_test_readiness.md) for the full preflight checklists and engineering readiness audit.

## Repository Layout

- `config/` — Active LiDAR & SLAM Toolbox configurations (`nidar_slam_icp_tabletop.yaml`, `nidar_x2_drone.yaml`, `nidar_lidar_mount.yaml`)
- `docs/` — Architecture, readiness (`physical_1m_altitude_test_readiness.md`), localization, MAVROS/PX4 docs, and `docs/assets/` SITL plots
- `px4_flight_tests/` — Autonomous Flight V1, physical altitude-only controller, SIH SITL runner, configs, tests, and logs
- `ros2_ws/src/nidar_frontier_exploration/` — Frontier detection & A* exploration ROS 2 package
- `script/` & `scripts/` — Mission utilities and LiDAR SLAM startup scripts
- `archive/retired_depth_camera/` — Retired RealSense D455 & OpenVINS files (`archive/COLCON_IGNORE`)

## Roadmap

1. Recalibrate CH4 RC trim (`1500 ± 5 us`) and characterize physical hover thrust + battery sag via a brief tethered `MANUAL` hover check.
2. Obtain human safety sign-off for a netted/tethered physical Autonomous Flight V1 test.
3. Measure `base_link -> laser_frame` (`config/nidar_lidar_mount.yaml`) and evaluate `/odom_icp` -> PX4 EKF2 (`EKF2_EV_CTRL`) for horizontal position hold.
4. Integrate `nidar_frontier_exploration` `/cmd_vel` outputs with PX4 offboard control for indoor autonomous exploration.
