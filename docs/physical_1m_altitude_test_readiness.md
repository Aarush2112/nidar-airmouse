# Physical 1 m Altitude-Hold Test Readiness (NIDAR STEP 39.0)

> [!CAUTION]
> **THIS DOCUMENT IS PREPARATION ONLY — NOT AUTHORIZATION TO FLY.**
> Physical command transmission remains hardcoded disabled (`COMMAND_TRANSMISSION_ENABLED = False`).

## 1. Objective and Scope

Prepare the dedicated physical YARI **altitude-only** controller (`px4_flight_tests/src/physical_altitude_control.py`, `px4_flight_tests/scripts/physical_altitude_hold_controller.py`, `px4_flight_tests/config/physical_altitude_hold_60s.json`) for a future controlled 1.0 m / 60 s altitude-hold test using PX4 onboard attitude/rate stabilization and companion-computer vertical altitude feedback.

Out of scope for this test: VIO, LiDAR horizontal localization, SIH simulation controller, and autonomous X/Y position hold.

## 2. Hardware and Software Versions

| Component | Version / Identifier |
|---|---|
| Companion Computer | Raspberry Pi 5, Ubuntu 24.04.5 ARM64 |
| ROS 2 & Middleware | ROS 2 Jazzy, MAVROS 2.16.0 (`ROS_DOMAIN_ID=0`) |
| Flight Controller | Physical YARI FMU v6X.x (`/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00:115200`) |
| Firmware | PX4 v1.17.0 (`expected_autopilot=12`, `expected_vehicle_type=2`) |

## 3. Required Preflight Inspections

- Confirm **propellers removed** for all bench/telemetry checks.
- Confirm battery voltage `>= 14.8 V` (fresh within `4.0 s`) and FCU `armed == False`.
- Confirm preflight mode is `MANUAL` or `AUTO.LOITER`.
- Confirm FCU identity (`HEARTBEAT` + `AUTOPILOT_VERSION` via `/mavros/vehicle_info/get` and `/mavros/mavlink/from`) matches PX4 `1.17.0`.

## 4. Controller Architecture

- **Decoupled Physical Controller**: `PhysicalAltitudeStateMachine` + `VerticalThrustController` + `LockedSetpointPublisher`.
- **Setpoint Format**: `AttitudeThrustSetpoint` (`type_mask=7` ignoring roll/pitch/yaw body rates, level quaternion from current yaw, scalar collective thrust in `[0.12, 0.65]`).
- **Control Loop**: `30.0 Hz`, `max_control_dt_s = 0.10 s`.
- **PID & Limits**: `kp_z=0.25`, `ki_z=0.02`, `kd_z=0.15`, `integral_limit=0.15` (derivative-on-measurement, anti-windup clamping), `max_thrust_slew_rate_per_s=0.25`.
- **Origin & Altitude Reference**: Captures `z_origin` after `settle_s=0.5 s` with `|vz| <= 0.15 m/s`; climbs at `0.20 m/s` to `z_origin + 1.0 m`, holds for `60.0 s` (`±0.10 m` tolerance), descends at `0.20 m/s`.

## 5. Telemetry Prerequisites

| Topic / Service | Timeout | Required Validity |
|---|---|---|
| `/mavros/state` | `2.0 s` | `connected=True`, `armed`, `mode` |
| `/mavros/local_position/pose` | `0.25 s` | Finite `z` and orientation quaternion |
| `/mavros/local_position/velocity_local` | `0.25 s` | Finite `vz` |
| `/mavros/estimator_status` | `2.0 s` | `attitude_status_flag`, `pos_vert_abs_status_flag`, `velocity_vert_status_flag` all `True` |
| `/mavros/battery` | `4.0 s` | Finite `voltage >= 14.8 V` |
| `/mavros/extended_state` | `1.5 s` | `landed_state` (`LANDED_STATE_ON_GROUND = 1`) |
| `/mavros/vehicle_info/get` | Startup | Firmware `1.17.0`, `autopilot=12`, `vehicle_type=2` |

## 6. Propeller-Off Bench Procedure

1. Verify propellers are removed and area is clear.
2. Connect YARI FMU v6X.x via `/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00`.
3. Launch MAVROS: `ros2 launch mavros px4.launch fcu_url:=/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00:115200`.
4. Run `python3 px4_flight_tests/scripts/physical_altitude_hold_controller.py --duration 30.0`.
5. Verify `COMMAND_TRANSMISSION_ENABLED=False`, `published_count=0`, `origin_captured=True`, and zero `/mavros/setpoint_raw/attitude` messages transmitted.

## 7. Abort Conditions

The controller fails closed (`should_publish=False`, `thrust=None`) and aborts on:
- Telemetry stale/missing (`/mavros/local_position/*` `> 0.25 s`, `state`/`estimator` `> 2.0 s`, `battery` `> 4.0 s`)
- Control-loop timer stall (`dt_s > 0.10 s` or non-finite/non-positive `dt_s`)
- Attitude or vertical estimator flag invalid
- Battery voltage `< 14.8 V`
- Pilot mode change out of `OFFBOARD` or disarm
- `z_rel > 1.2 m` or `z_rel < -0.3 m` or `|vz| > 0.45 m/s`
- Phase timeout (`90.0 s`) or overall task timeout (`150.0 s`)
- `landing_unconfirmed_timeout` if descent threshold is reached without fresh `LANDED_STATE_ON_GROUND`

## 8. Landing and Touchdown Confirmation

- Descent targets `z_origin` at `0.20 m/s`.
- `descent_threshold_reached` requires `z_rel <= 0.15 m` and `|vz| <= 0.15 m/s` sustained for `0.5 s`.
- `touchdown_confirmed` additionally requires fresh `/mavros/extended_state` (`<= 1.5 s`) reporting `landed_state == 1` (`LANDED_STATE_ON_GROUND`).

## 9. Emergency and RC Mode-Selection Considerations

- **Horizontal Drift**: Altitude-only control provides **no** X/Y position hold; horizontal drift will occur indoors.
- **AUTO.LAND Fallback**: With `POS_HORIZ_REL=0`, PX4 `AUTO.LAND` falls back to unpositioned `DESCEND`.
- **Kill Switch & CH5**: Hardware RC kill switch (`RC_MAP_KILL_SW`) and CH5 mode-switch override must be independently verified on the bench with propellers removed before any flight authorization.

## 10. Remaining Blockers & Separated Readiness Checklist

### A. Software Validation (Offline)
- [x] `COMMAND_TRANSMISSION_ENABLED = False` hardcoded and verified (`physical_altitude_control.py`, `physical_altitude_hold_controller.py`).
- [x] `px4_flight_tests/tests/` unit & safety tests passing (`76 passed`).
- [x] `py_compile`, config validation (`altitude_target_m=1.0`, `battery_timeout_s=4.0`, `max_control_dt_s=0.10`, `hover_thrust_calibrated=false`), and `git diff --check` passing.

### B. Propeller-Off Hardware Validation
- [x] Read-only MAVROS telemetry verified on disarmed YARI FMU v6X.x (`connected=True`, `armed=False`, `battery=16.72V`, `att=True`, `vel_vert=True`, `pos_vert_abs=True`, `landed_state=1`, `pos_horiz_rel=False`, `vel_horiz=False`, `const_pos=True`).
- [x] STEP 36.46 60 s telemetry-only integration passed (`264/267` readiness checks, zero setpoints published).
- [ ] Verify hardware RC kill-switch mapping (`RC_MAP_KILL_SW != 0`) and physical kill-switch response (propellers off).
- [ ] Re-verify CH5 mode-switch override behavior under active RC transmitter.

### C. Flight-Specific Safety Review
- [ ] Calibrate physical `MPC_THR_HOVER` / `hover_thrust_reference` (`hover_thrust_calibrated` is currently `false`; `0.50` is uncalibrated).
- [ ] Mitigate or accept indoor horizontal drift risk (altitude-only controller has no X/Y hold; `POS_HORIZ_REL=0`).
- [ ] Complete tethered / safety-netted flight-test hazard review.

### D. Physical Flight Authorization
- [ ] Explicit human safety sign-off to unlock `COMMAND_TRANSMISSION_ENABLED` (not authorized in STEP 39.0 / 39.1).

## 11. Consolidated Evidence & Separate Readiness Verdicts (STEP 39.1)

### Evidence Distinction
- **RC mapping & CH5 mode switching**: Verified on physical YARI **while disarmed** (`yari_rc_verification_20261204_2312.json`, `yari_ch5_fltmode_36_38_20261204_2320.json`, `yari_ch5_mode_verify_20261205_0949.txt`). `COM_FLTMODE1=0` (MANUAL), `COM_FLTMODE4=7` (OFFBOARD), `COM_FLTMODE6=11` (AUTO.LAND).
- **Software arming / preflight readiness checks**: Verified in offline unit tests and STEP 36.46 / 39.0 read-only telemetry (`yari_estimator_audit_20261205_1003.txt`, `yari_telemetry_integration_20261205_1056.txt`).
- **Physical FCU arming & actual flight**: **NOT TESTED** (`armed=False` in every hardware log; zero motor outputs or flights executed).

### Separate Flight-Readiness Verdicts

| Domain | Verdict | Evidence / Basis |
|---|---|---|
| **RC mapping readiness** | **PASS** (Bench, Disarmed) | `yari_rc_verification_20261204_2312.json` (CH1–6 verified; CH4 rest `1548–1550 us`, CH3 max `1917 us`) |
| **CH5 flight-mode selection** | **PASS** (Bench, Disarmed) | `yari_ch5_mode_verify_20261205_0949.txt` (`MANUAL`, `OFFBOARD`, `AUTO.LAND` transitions verified disarmed) |
| **Software arming readiness** | **CONDITIONAL PASS** | Preflight estimator/readiness software checks pass (`ATTITUDE=1`, `POS_VERT_ABS=1`, `VEL_VERT=1`); physical FCU arming **NOT TESTED** |
| **Physical telemetry readiness** | **PASS** (Read-Only, Disarmed) | STEP 36.46 (`264/267`) & STEP 39.0 live MAVROS (`connected=True`, `battery=16.72V`, `landed_state=1`, zero setpoints) |
| **Altitude-controller software readiness** | **PASS** (Offline & Locked) | `COMMAND_TRANSMISSION_ENABLED=False`, `create_publisher_calls=0`, `76 passed` in `px4_flight_tests/tests/` (`6 passed` in `test_physical_altitude_hold.py`) |
| **Hover-thrust calibration readiness** | **FAIL** (Uncalibrated) | `hover_thrust_calibrated=false`; `hover_thrust_reference=0.50` is uncalibrated |
| **Horizontal stability readiness** | **FAIL** | `pos_horiz_rel=False`, `vel_horiz=False`, `const_pos=True`, `EKF2_EV_CTRL=0`; no X/Y hold |
| **Landing & emergency readiness** | **FAIL** | `RC_MAP_KILL_SW=0`, `CBRK_FLIGHTTERM=121212`; `AUTO.LAND` falls back to unpositioned `DESCEND` |
| **Overall physical flight authorization** | **NO-GO (NOT AUTHORIZED)** | Blocked until kill-switch mapping, hover-thrust calibration, and explicit safety sign-off |

## 12. Fast-Track 1 m Altitude Test Readiness Decision

To reach a controlled 1.0 m altitude-only test as soon as responsibly possible **without** waiting to procure a dedicated load-cell thrust stand:

### 12.1 Evidence Summary (Verified vs. Assumed vs. Missing)
- **Verified**: YARI FMU v6X.x (`PX4 v1.17.0`, `SYS_AUTOSTART=4014`, `CA_ROTOR_COUNT=4`), 4S `5200 mAh` battery config (`16.72 V` unloaded), CH1–6 RC mapping & live CH5 `MANUAL`/`OFFBOARD`/`AUTO.LAND` switching (disarmed), vertical estimator (`ATTITUDE=1`, `POS_VERT_ABS=1`, `VEL_VERT=1`), and offline safety-locked controller tests (`76 passed`, `COMMAND_TRANSMISSION_ENABLED=False`).
- **Assumed / Uncalibrated**: `hover_thrust_reference = 0.50` (`hover_thrust_calibrated: false`), `MPC_THR_HOVER = 0.50`.
- **Missing**: Actual all-up aircraft weight ($m_{\text{AUW}}$), motor/ESC/propeller specifications, battery voltage/current under motor load, thrust data, and live CH7 actuation.

### 12.2 Controller Assessment (`SET_ATTITUDE_TARGET`)
- **Validated**: Bounds (`[0.12, 0.65]`), thrust slew limit (`0.25 /s`), anti-windup, `dt_s <= 0.10 s` stall abort, and `COMMAND_TRANSMISSION_ENABLED = False` are verified in code/tests.
- **Cannot Be Inferred**: Whether `0.50` matches actual hover thrust (risking a takeoff climb surge if $u_{\text{hover}} \ll 0.50$, or saturation at `0.65` if $u_{\text{hover}} > 0.62$) and whether loaded 4S voltage stays above `14.8 V`.

### 12.3 Recovery & Containment
- Altitude-only control provides **no** X/Y hold (`pos_horiz_rel=False`, `const_pos=True`); lateral drift will occur.
- `AUTO.LAND` (via CH5 HIGH, `NAV_RCL_ACT=3`, or `COM_OBL_RC_ACT=4`) falls back to unpositioned `DESCEND` (`0.7 m/s`).
- `RC_MAP_KILL_SW` is emergency-only (immediate free-fall), **never** routine airborne recovery.

### 12.4 Genuine Remaining Blockers (Fast-Track)

| # | Blocker | Existing Evidence | Why It Matters | Minimum Practical Resolution (No Load-Cell Stand) | Blocks Flight Auth? |
|---|---|---|---|---|---|
| **1** | **Hardware RC Kill Switch (`RC_MAP_KILL_SW=0`)** | `RC_MAP_KILL_SW=0`, `CBRK_FLIGHTTERM=121212`; CH7 static `1500–1501 us` | Stick override is disabled in `OFFBOARD` (`COM_RC_OVERRIDE=1`); emergency motor cut is required for tethered testing | Actuate a guarded 2-pos TX switch on CH7 (`~1000 / ~2000 us`), verify CH5/CH6 isolation & RX failsafe, and set `RC_MAP_KILL_SW=7` | **YES** |
| **2** | **Uncalibrated Hover Thrust (`0.50`) & Unknown AUW/Sag** | `hover_thrust_calibrated=false`; AUW, motor/ESC/prop specs & loaded voltage missing | Guessing `0.50` risks climb surge or `0.65` saturation and unverified `14.8 V` sag margin | Weigh aircraft ($m_{\text{AUW}}$), record propulsion specs, and run a brief **tethered `MANUAL` hover check (`10–20 cm`, `3–5 s`)** logging throttle & `/mavros/battery` voltage to calibrate `hover_thrust_reference` & `MPC_THR_HOVER` | **YES** |
| **3** | **Horizontal Drift & `AUTO.LAND` Containment** | `pos_horiz_rel=False`, `vel_horiz=False`, `const_pos=True` | Both `OFFBOARD` altitude hold and `AUTO.LAND -> DESCEND` drift laterally | Conduct test inside a **cleared, netted / soft-tethered indoor containment zone** with pilot CH5 `MANUAL` takeover readiness | **YES** (for untethered; resolved by containment) |
| **4** | **Software Transmission Lock** | `COMMAND_TRANSMISSION_ENABLED = False` | Hardcoded lock prevents any setpoint publication | Human safety sign-off to unlock only after Blockers 1–3 are resolved | **YES** |

## 13. STEP 40 Final 1 m Altitude-Hold Implementation & Validation

- **Simulation & Preflight Runner**:
  - `px4_flight_tests/src/final_1m_altitude_runner.py`
  - `px4_flight_tests/scripts/final_1m_altitude_hold.py` (`--mode simulation` and `--mode preflight`)
  - Reuses `physical_altitude_control.py` PID gains, safety limits, and hardcoded `COMMAND_TRANSMISSION_ENABLED = False` without altering physical controller safety behavior.
- **Simulation Mode Result (`--mode simulation`)**:
  - `final_phase = complete`, `max_altitude_m = 1.0123 m`, `descent_threshold_reached = True`, `touchdown_confirmed = True`, `published_count = 0`, `flight_ready_claim = False`.
  - Simulation validates software state-machine and PID logic only; it does **not** establish physical flight readiness.
- **Physical Telemetry-Only Preflight Result (`--mode preflight`)**:
  - `Verdict: NO-GO` (`px4_flight_tests/logs/final_1m_preflight_20261205_133137.txt`).
  - Failed conditions reported: FCU identity not received within 8 s window, `hover_thrust_calibrated is false`, `RC_MAP_KILL_SW=0`, `COMMAND_TRANSMISSION_ENABLED is hardcoded False`, and horizontal position/velocity estimator invalid.
- **Automated Tests (`px4_flight_tests/tests/`)**:
  - `82 passed in 1.81s` (including `6` new STEP 40 tests in `test_final_1m_altitude_hold.py` covering 1.0 m/60 s simulation, sensor loss, stale telemetry, altitude overshoot, thrust saturation, timer stalls, battery warnings, landing detection, and GO/NO-GO reporting).

## 14. Autonomous Flight V1 (Barometer-Only, RC CH5 Trigger) Readiness

- **Implemented Modules**:
  - `px4_flight_tests/src/autonomous_flight_v1.py` (`AutonomousFlightV1Supervisor`, `MissionV1State`: `IDLE -> READY -> AUTO_REQUESTED -> TAKEOFF -> STABILIZE -> HOVER -> LAND -> COMPLETE` + `ABORT`)
  - `px4_flight_tests/scripts/autonomous_flight_v1_node.py` (ROS 2 Jazzy node + simulation/telemetry-only CLI)
  - `px4_flight_tests/config/baro_altitude_hold_10s.json` (`1.0 m` target, `10.0 s` hover, `±0.20 m` tolerance, `external_lidar_required=false`, `tf02_pro_required=false`)
  - `px4_flight_tests/tests/test_autonomous_flight_v1.py` (`97 passed in 1.77s` across full `px4_flight_tests/tests/`)
- **Simulation Verification**:
  - `autonomous_flight_v1_node.py --mode simulation` completed `IDLE -> READY -> AUTO_REQUESTED -> TAKEOFF -> STABILIZE -> HOVER -> LAND -> COMPLETE` with `hover=10.033 s`, `max_z=1.0125 m`, `published=0`, `COMMAND_TRANSMISSION_ENABLED=False`.
- **PX4 v1.17.0 Parameter Audit (Read-Only)**:
  - `EKF2_HGT_REF=1` (barometer height reference), `COM_FLTMODE1=0` (`MANUAL`), `COM_FLTMODE4=7` (`OFFBOARD`), `COM_FLTMODE6=11` (`AUTO.LAND`), `COM_DISARM_LAND=2.0 s`, `COM_OBL_RC_ACT=4`, `NAV_RCL_ACT=3`, `COM_RC_OVERRIDE=1`, `RC_MAP_KILL_SW=0`, `MPC_THR_HOVER=0.5`.
- **Propeller-Free Bench & RC Checklists**:
  - [x] CH1–CH6 mapping & CH5 `MANUAL` / `OFFBOARD` / `AUTO.LAND` transitions verified disarmed.
  - [ ] Verify CH5 `MANUAL -> AUTO (OFFBOARD)` trigger & `ABORT` on `MANUAL`/`AUTO.LAND` in `autonomous_flight_v1_node.py --mode telemetry-only` (props off).
  - [ ] Assign and verify hardware kill switch (`RC_MAP_KILL_SW=7`) on CH7 (props off).
- **Native PX4 Altitude & Hover-Thrust Validation (Pending)**:
  - [ ] Verify native PX4 `ALTCTL` / `MANUAL` hover stability and measure actual hover throttle (`u_hover`) + under-load battery sag (`>= 14.8 V`) in a tethered/netted indoor area before unlocking `COMMAND_TRANSMISSION_ENABLED`.
- **GO / NO-GO Criteria for Physical V1 Flight**:
  - **Current Verdict: NO-GO** — requires: (1) protected/netted indoor arena with horizontal drift containment, (2) independent visual/physical height reference, (3) verified pilot CH5 takeover & `RC_MAP_KILL_SW`, (4) calibrated `hover_thrust_reference` & `MPC_THR_HOVER`, (5) validated failsafes, and (6) explicit human sign-off to unlock `COMMAND_TRANSMISSION_ENABLED`.
- **Emergency Recovery Procedure**:
  - **Primary airborne recovery**: Flip CH5 to `MANUAL` (`1000 us`) for immediate pilot stick control, or `AUTO.LAND` (`2000 us`) for PX4 descent (`0.7 m/s`, auto-disarm `2.0 s` after touchdown).
  - **Last-resort emergency cut**: Activate `RC_MAP_KILL_SW` (once mapped) only if flyaway/collision threatens safety.

## 15. Phase 2 Hardware Integration & Pre-Flight Verification

- **PX4 v1.17.0 `OFFBOARD` Entry Audit**:
  - `offboardCheck.cpp:42-67` requires an active `SET_ATTITUDE_TARGET` stream (`>= 2 Hz`) **before** CH5 selects `OFFBOARD` (`COM_FLTMODE4=7`). In `autonomous_flight_v1.py`, `AUTO_REQUESTED` gates on `setpoint_stream_ready`; while `COMMAND_TRANSMISSION_ENABLED=False`, `SET_ATTITUDE_TARGET` is never streamed.
  - `mavlink_receiver.cpp:1664` ignores `SET_ATTITUDE_TARGET` immediately when `nav_state != OFFBOARD`; CH5 `MANUAL` (`1000 us`) or `AUTO.LAND` (`2000 us`) provides immediate pilot takeover (`COM_RC_OVERRIDE=1` disables stick override).
- **Physical YARI Telemetry-Only Integration (`v1_telemetry_only_20261227_122730.json`)**:
  - **Passed**: `30 Hz` loop (`300` records in 10 s, zero timer-stall aborts after fixing startup `last_step` initialization in `autonomous_flight_v1_node.py`), `estimator_healthy=True` (baro EKF), `landed_state=1`, `vertical_velocity_m_s=-0.0008 m/s`, `published_count=0`, `COMMAND_TRANSMISSION_ENABLED=False`.
  - **Not Verified Live in V1 Node**: RC transmitter was offline during this run (`rc_switch_position=UNKNOWN`, `comm_healthy=False`); live CH5 `MANUAL -> AUTO` trigger and `MANUAL`/`LAND` cancellation in `autonomous_flight_v1_node.py` remain pending with RC TX powered on.
- **PX4 SITL (`sihsim_quadx`) Status**:
  - `/home/drone/NIDAR_PX4_SITL/build/px4_sitl_default/bin/px4` (`v1.17.0`) verified present by `check_sitl.sh`; closed-loop V1 flight against PX4 SITL is **NOT VERIFIED** (SIH did not complete MAVROS handshake in the 8 s window and `COMMAND_TRANSMISSION_ENABLED=False` suppresses `SET_ATTITUDE_TARGET` transmission).
- **Emergency Switch & Failsafe Verification**:
  - `RC_MAP_KILL_SW=0`, `CBRK_FLIGHTTERM=121212` (unmapped); `COM_OBL_RC_ACT=4` (`1.0 s`), `NAV_RCL_ACT=3` (`0.5 s`) -> `AUTO.LAND` -> unpositioned `DESCEND` (`POS_HORIZ_REL=0`).

## 16. Phase 3 RC Transmitter Verification & SITL Isolation

- **Live RC Link & Channel Values (`phase3_rc_verification_20261227.json`)**:
  - `RSSI = 40`, `8` channels, `armed = False` throughout, `COMMAND_TRANSMISSION_ENABLED = False`, `published_count = 0`.
  - CH1 `1497–1498 us`, CH2 `1502–1504 us`, CH3 `1000–1001 us`, CH4 `1549–1551 us`, CH6 `900–901 us` (disarmed), CH7 `1500–1501 us`, CH8 `1500–1501 us`.
- **CH5 Interactive Verification (`RC_MAP_FLTMODE = 5`)**:
  - `MANUAL (LOW)`: `1000–1001 us` -> PX4 `MANUAL` (`v1_telemetry_only_20261227_173459.json`, `v1_telemetry_only_20261227_173722.json`).
  - `AUTO (MIDDLE)`: `1500–1501 us` -> PX4 `OFFBOARD` (`v1_telemetry_only_20261227_173542.json`). Startup-in-`AUTO` protection verified (`state=IDLE`, `published=0`).
  - `LAND (HIGH)`: `2000–2001 us` -> PX4 `AUTO.LAND`.
- **CH7 Emergency Switch**: **NOT TESTED** per operator; `RC_MAP_KILL_SW = 0`, `CBRK_FLIGHTTERM = 121212`.
- **PX4 SITL Handshake & Isolation**:
  - Diagnosed missing `/home/drone/NIDAR_PX4_SITL` (binary at `/home/drone/recovered-isro/NIDAR_PX4_SITL/build/px4_sitl_default/bin/px4`) and `start_sih_mavros.sh` `AMENT_TRACE_SETUP_FILES` unbound variable under `set -u`.
  - Created `px4_flight_tests/scripts/sitl_v1_mission_runner.py` (`ROS_DOMAIN_ID=76` only, physical `COMMAND_TRANSMISSION_ENABLED=False` untouched); verified live PX4 SIH MAVROS handshake (`connected=True`, `mode='AUTO.LOITER'`).

## 17. Updated RC Policy, CH4/CH6 Audit & PX4 SIH SITL Log Analysis

- **Updated RC Channel Policy (Autonomous Flight V1)**:
  - CH1–CH4: Standard flight controls; CH5: `MANUAL` (`1000 us`) / `OFFBOARD` (`1500 us`) / `AUTO.LAND` (`2000 us`); CH6: `ARM` / `DISARM` (`RC_MAP_ARM_SW=6`); CH7 & CH8: Unused (`RC_MAP_KILL_SW=0`, `CBRK_FLIGHTTERM=121212` unchanged).
- **Emergency Recovery Without Dedicated Kill Switch**:
  - Primary airborne recovery is CH5 `MANUAL` (`1000 us`) or `AUTO.LAND` (`2000 us`, `DESCEND` fallback at `0.7 m/s`), plus CH6 `DISARM` once landed (`COM_DISARM_LAND=2.0 s`; note PX4 inhibits in-air disarm on `RC_MAP_ARM_SW` while flying). Physical flight requires tethered/netted containment and explicit human safety sign-off (not waived).
- **CH6 & CH4 Parameter Audit (`yari_param_baseline_20261204_2254.json`)**:
  - **CH6**: `RC_MAP_ARM_SW=6`, `RC6_MIN=1000`, `RC6_MAX=2000`; observed `900–901 us` (disarmed) in Phase 3 and `1000/2001 us` in `yari_rc_verification_20261204_2312.json` (`armed=False`).
  - **CH4**: Observed resting PWM `1549–1551 us` vs `RC4_TRIM=1534.0` (`+16 us` offset exceeds `10 us` deadzone) -> **RC recalibration recommended** before flight to avoid yaw drift in `MANUAL`.
- **PX4 v1.17.0 SIH SITL Flight-Log Analysis**:
  - `sitl_v1_mission_20261227_175420.json`: Completed `READY -> AUTO_REQUESTED -> TAKEOFF -> STABILIZE -> HOVER (10.041 s) -> LAND` (`max_rel_altitude_m=1.0831 m`), then timed out in `LAND` (`landing_or_disarm_confirmation_timeout`) because `hover_thrust_reference=0.50` is above `sihsim_quadx`'s `~0.27` hover thrust and `z_ref` stopped at `z_origin`, keeping thrust at `0.27–0.31` so the vehicle floated at `0.75–0.89 m`.
  - `sitl_v1_takeover_20261227_175905.json`: CH5 `MANUAL` takeover immediately triggered `ABORT` (`pilot_rc_takeover:MANUAL`) and PX4 exited `OFFBOARD` (`['OFFBOARD', 'AUTO.RTL']`).
  - `sitl_v1_offboard_loss_20261227_175942.json`: Aborted on `vertical_speed_limit_breach:vz=0.457` during climb due to the `0.50` vs `~0.27` hover-thrust mismatch before `offboard_loss` injection.
- **Updated GO / NO-GO Assessment**: **NO-GO for Physical Flight** — blocked by: (1) uncalibrated `hover_thrust_reference` / `MPC_THR_HOVER`, (2) `LAND` descent thrust floor / `AUTO.LAND` handoff refinement, (3) CH4 RC recalibration, (4) netted/tethered indoor containment, and (5) `COMMAND_TRANSMISSION_ENABLED=False` safety sign-off.

## 18. Isolated PX4 SITL Repeatability, Failsafe Validation & CH4 Checklist

- **Separated Configurations**:
  - SITL-only: `px4_flight_tests/config/sitl_baro_altitude_hold_10s.json` (`profile: sitl_sih_baro_v1`, `ROS_DOMAIN_ID=76`, `127.0.0.1:14540`, `max_vertical_speed_m_s=0.85` above PX4 `MPC_LAND_SPEED=0.70 m/s`, `kd_z=0.22`).
  - Physical-only: `px4_flight_tests/config/baro_altitude_hold_10s.json` (`hover_thrust_calibrated=false`; no SITL parameters transferred).
- **Root Causes Resolved for SITL Completion**:
  1. `LAND` handoff to PX4 `AUTO.LAND` + `z_ref` ramp below `z_origin` (`-0.6 m`) + `-0.75 m` landing barometer drift floor (`autonomous_flight_v1.py`) enabled reliable `LANDED_STATE_ON_GROUND` and PX4 `COM_DISARM_LAND` auto-disarm (`COMPLETE`).
  2. Neutral `/mavros/manual_control/send` in SITL eliminated `manual_control_signal_lost` -> `AUTO.RTL` during CH5 `MANUAL` takeover, verifying clean `OFFBOARD -> MANUAL`.
- **3 Consecutive Complete SITL V1 Missions (`ROS_DOMAIN_ID=76`)**:
  - Run 1 (`sitl_v1_mission_20261227_183028.json`): `max_z=1.1151 m`, `hover=10.005 s`, `state=COMPLETE`, `touchdown_and_px4_disarm_confirmed` (`landed_state=1`), `abort=None`.
  - Run 2 (`sitl_v1_mission_20261227_183114.json`): `max_z=1.1195 m`, `hover=10.016 s`, `state=COMPLETE`, `touchdown_and_px4_disarm_confirmed` (`landed_state=1`), `abort=None`.
  - Run 3 (`sitl_v1_mission_20261227_183200.json`): `max_z=1.1426 m`, `hover=10.011 s`, `state=COMPLETE`, `touchdown_and_px4_disarm_confirmed` (`landed_state=1`), `abort=None`.
- **SITL Failsafe Runs**:
  - CH5 Takeover (`sitl_v1_takeover_20261227_181527.json`): `max_z=1.1639 m`, `state=ABORT` (`pilot_rc_takeover:MANUAL`), `post_fault_modes=['OFFBOARD', 'MANUAL']`.
  - OFFBOARD Loss (`sitl_v1_offboard_loss_20261227_183328.json`): `max_z=0.6276 m`, `state=ABORT` (`unexpected_mode_change:AUTO.RTL`), `post_fault_modes=['OFFBOARD', 'AUTO.RTL']`.
  - Landing Without Horizontal Position (`sitl_v1_land_no_horiz_20261227_183242.json`, `EKF2_GPS_CTRL=0`): `max_z=1.0809 m`, `hover=10.05 s`, `state=ABORT` (`altitude_envelope_breach:z_rel=-0.753` during unanchored baro `AUTO.LAND -> DESCEND`, `last_landed=4`).
- **CH4 RC Recalibration Checklist (Before Physical Flight)**:
  - [ ] Center CH4 (Yaw) transmitter sub-trim to `1500 ± 5 us` (currently `1549–1551 us` vs `RC4_TRIM=1534.0`).
  - [ ] Run PX4 RC calibration (props removed) and verify `|CH4_rest - RC4_TRIM| < RC4_DZ`.
  - [ ] Re-verify CH5 (`1000/1500/2000 us`) and CH6 (`ARM/DISARM`) after calibration.
- **Automated Tests**: `99 passed in 1.90s` (`px4_flight_tests/tests/`), `COMMAND_TRANSMISSION_ENABLED = False`.
- **Updated GO / NO-GO**: **PASS for Isolated SITL V1 Mission**; **NO-GO for Physical Flight** (blocked by CH4 recalibration, physical hover-thrust characterization, netted/tethered containment, and safety sign-off).

## 19. Final V1 Validation Summary (GPS-Denied Landing & OFFBOARD-Loss)

- **GPS-Denied Landing Fix (`autonomous_flight_v1.py`)**: During PX4-managed `LAND` (`AUTO.LAND`), negative barometer drift below `z_origin_m` no longer triggers a false floor abort while ceiling (`altitude_limit_m`) and vertical-speed checks remain active.
- **GPS-Denied SITL Mission (`sitl_v1_land_no_horiz_20261227_184232.json`, `EKF2_GPS_CTRL=0`)**:
  - **PASS**: `max_z=1.123 m`, `hover=10.011 s`, `state=COMPLETE`, `touchdown_and_px4_disarm_confirmed:z_rel=-0.166`, `landed_state=1`.
- **OFFBOARD-Loss Recovery (`sitl_v1_offboard_loss_20261227_184309.json`)**:
  - Injected during `HOVER` (`hover=2.502 s`, `max_z=1.0902 m`). Supervisor aborted (`unexpected_mode_change:AUTO.RTL`); PX4 descended and landed (`last_landed=1`). Note: SITL defaulted to `AUTO.RTL` without rebooting after runtime param set, whereas physical YARI is configured with `COM_OBL_RC_ACT=4` (`AUTO.LAND` -> `DESCEND` fallback).
- **Automated Tests**: **`100 passed in 1.95s`** (`px4_flight_tests/tests/`), `COMMAND_TRANSMISSION_ENABLED = False`.
- **Remaining Physical Flight Blockers**: (1) CH4 yaw trim recalibration (`1549–1551 us` vs `RC4_TRIM=1534`), (2) physical hover-thrust & battery-sag characterization (`hover_thrust_calibrated=false`), (3) netted/tethered indoor drift containment, and (4) explicit human safety approval.
- **GO / NO-GO Breakdown**:
  - **Nominal PX4 SITL**: **GO (PASS)**
  - **GPS-Denied PX4 SITL**: **GO (PASS)**
  - **Indoor Failsafe Recovery**: **CONDITIONAL (SITL takeover & landing verified; physical `COM_OBL_RC_ACT=4` `DESCEND` drift requires containment)**
  - **Physical Autonomous Flight**: **NO-GO**

## 20. Repository Sync, CH4 Measurement & Physical Pre-Flight Review

- **GitHub Synchronization**: Pushed `6c7cbff`, `fbe8a4f`, `b31e7b4` cleanly to `origin/main` (`06aa35c..b31e7b4`).
- **CH4 Post-Adjustment Measurement (Read-Only, Disarmed)**:
  - Observed `/mavros/rc/in` (`80` samples, `RSSI=40`, `mode='MANUAL'`, `armed=False`): `CH4 = 1548–1549 us` (isolation verified: `CH1=1498–1499`, `CH2=1502–1503`, `CH3=1000–1001`, `CH5=1000–1001`, `CH6=900–901`, `CH7/8=1500–1501`).
  - **Status**: **NOT YET RESOLVED** — `1548–1549 us` remains `+14–15 us` above `RC4_TRIM=1534.0` (`> 10 us` deadzone). Ensure FS-i6 subtrim change is saved (long-press `CANCEL`) to reach `1500 ± 5 us` and/or run PX4 RC calibration.
- **SITL `AUTO.RTL` vs. Physical `AUTO.LAND`/`DESCEND`**:
  - SITL defaults `COM_OBL_RC_ACT=0` (`Position mode` -> `AUTO.RTL` fallback). Physical YARI has `COM_OBL_RC_ACT=4` (`Land mode`, `COM_OF_LOSS_T=1.0 s`), which commands `AUTO.LAND` -> unpositioned `DESCEND` (`0.7 m/s`) indoors (`POS_HORIZ_REL=0`).
- **Hover-Thrust, Battery Sag & Containment**:
  - Physical flight requires tethered/netted indoor containment, CH5 `MANUAL`/`AUTO.LAND` pilot takeover readiness, and a brief tethered `MANUAL` hover check to calibrate `hover_thrust_reference`, `MPC_THR_HOVER`, and verify 4S voltage `>= 14.8 V` under load.
- **Physical GO / NO-GO**: **NO-GO** (`COMMAND_TRANSMISSION_ENABLED = False`).

## 21. Final Physical Pre-Flight Readiness Validation (QGC RC Calibrated)

- **QGC RC Recalibration Verified (Read-Only, Disarmed, Props Removed)**:
  - Live `/mavros/rc/in` (`80` samples, `RSSI=40`, `mode='MANUAL'`, `armed=False`):
    - `CH1` (Roll): `1497–1498 us`
    - `CH2` (Pitch): `1503–1504 us`
    - `CH3` (Throttle): `1000–1001 us`
    - `CH4` (Yaw): **`1550–1551 us`**
    - `CH5` (Mode, `RC_MAP_FLTMODE=5`): `1000–1001 us` (`MANUAL`)
    - `CH6` (Arm, `RC_MAP_ARM_SW=6`): `900–901 us` (`DISARM`)
    - `CH7–CH8`: `1500–1501 us` (unused; `RC_MAP_KILL_SW=0`)
  - Calibrated PX4 Parameters (`/mavros/param` pull): `RC4_MIN = 1051.0`, **`RC4_TRIM = 1551.0`**, `RC4_MAX = 2000.0` (`|CH4_rest - RC4_TRIM| <= 1.0 us`, within PX4 default `10 us` deadzone -> **PASS**).
- **YARI-Mirrored SITL Failsafe Check (`COM_OBL_RC_ACT=4`, `EKF2_GPS_CTRL=0`, `COM_ARM_WO_GPS=1`)**:
  - Runtime parameter mirror confirmed (`COM_OBL_RC_ACT=4`, `EKF2_GPS_CTRL=0`, `COM_ARM_WO_GPS=1`).
  - SITL arming in `MANUAL` without an active `/mavros/manual_control/send` stream was rejected by PX4 `COM_RC_IN_MODE` (`sitl_v1_offboard_loss_20261227_191448.json`), so live YARI-mirrored `COM_OBL_RC_ACT=4` (`AUTO.LAND -> DESCEND`) remains source-verified (`commander_params.c:356-369`, `failsafe.cpp`) alongside SITL `AUTO.RTL` landing (`sitl_v1_offboard_loss_20261227_184309.json`, `landed_state=1`).
- **Final Physical Flight Readiness Checklist**:
  - [x] QGC RC recalibration & CH4 trim (`RC4_TRIM = 1551.0` matching `1550–1551 us`).
  - [x] CH5 `MANUAL` / `OFFBOARD` / `AUTO.LAND` verified disarmed & CH6 `ARM`/`DISARM` isolated.
  - [x] Autonomous Flight V1 software (`100 passed`), nominal SITL (3/3 `COMPLETE`), GPS-denied SITL (`COMPLETE`), and `COMMAND_TRANSMISSION_ENABLED = False`.
  - [ ] Physical hover-thrust & under-load 4S battery-sag characterization (tethered `MANUAL` hover `10–20 cm`, `3–5 s`, logging throttle & `/mavros/battery >= 14.8 V`).
  - [ ] Protected / netted / soft-tethered indoor containment for horizontal drift (`POS_HORIZ_REL=0`, `AUTO.LAND -> DESCEND` fallback).
  - [ ] Explicit human safety approval to unlock `COMMAND_TRANSMISSION_ENABLED`.
- **Physical GO / NO-GO Assessment**: **NO-GO for Physical Autonomous Flight** (`COMMAND_TRANSMISSION_ENABLED = False`).

## 22. YARI-Mirrored SITL Failsafe & Hover Characterization Preparation

- **YARI-Mirrored SITL Failsafe Validation (`sitl_v1_offboard_loss_20261227_191942.json`)**:
  - **Root cause of earlier SITL arming block**: `ManualControl.z` was `500.0` (mid-throttle) instead of `0.0` (zero throttle); setting `z=0.0` enabled clean `MANUAL` arming with `EKF2_GPS_CTRL=0`, `COM_ARM_WO_GPS=1`, `COM_OBL_RC_ACT=4`.
  - **Verified In-Flight Recovery**: Climbed to `max_z = 1.1186 m`, hovered `2.643 s`, injected `offboard_loss` -> PX4 transitioned **`OFFBOARD -> AUTO.LAND`**, supervisor entered `ABORT` (`unexpected_mode_change:AUTO.LAND`), PX4 descended, confirmed `final_landed_state = 1` (`ON_GROUND`), and automatically disarmed (`final_armed = False`).
- **Telemetry-Only Hover Characterization Utility**:
  - Created `px4_flight_tests/scripts/hover_characterization_logger.py` (`20 Hz` read-only logging of `/mavros/state`, `/mavros/battery`, `/mavros/rc/in` CH3, `/mavros/local_position/*`, `/mavros/extended_state`; `COMMAND_TRANSMISSION_ENABLED = False`, zero publishers).
  - Verified on disarmed physical YARI (`hover_char_20261227_192014.json`): `121` samples in `6 s`, `min_v = 23.656 V`, `hover_samples = 0`.
- **Final Safety & Human Approval Checklist**:
  - [x] `COMMAND_TRANSMISSION_ENABLED = False` hardcoded and verified.
  - [x] QGC CH4 RC trim (`RC4_TRIM = 1551.0` matching `1550–1551 us`), CH5 (`MANUAL`/`OFFBOARD`/`AUTO.LAND`), CH6 (`ARM`/`DISARM`).
  - [x] Nominal SITL (3/3 `COMPLETE`), GPS-denied SITL (`COMPLETE`), CH5 takeover (`MANUAL`), and YARI-mirrored `offboard_loss` (`AUTO.LAND -> ON_GROUND -> disarmed`).
  - [ ] Supervised tethered `MANUAL` hover characterization using `hover_characterization_logger.py` (with actual flight battery; note `min_battery_voltage_v = 14.8 V` is configured for 4S `5200 mAh`).
  - [ ] Netted/soft-tethered indoor containment + independent physical height marker (`1.0 m`) + barometer drift awareness.
  - [ ] Explicit human safety sign-off before unlocking `COMMAND_TRANSMISSION_ENABLED`.
- **Final Physical GO / NO-GO**: **NO-GO for Physical Autonomous Flight** (Software & SITL **GO**; Physical Flight **NO-GO** until hover characterization, containment, and human approval).

## 23. Battery Discrepancy Investigation & Supervised Characterization Checklist

- **Battery Discrepancy Investigated (Live Read-Only YARI Telemetry)**:
  - Observed `BAT1_N_CELLS = 6` (changed from `4` in Dec 4 baseline), `BAT1_V_CHARGED = 4.20 V/cell`, `BAT1_V_EMPTY = 3.70 V/cell`, `BAT1_CAPACITY = 5200.0 mAh`, `BAT1_SOURCE = 0`.
  - Live `/mavros/battery`: `voltage = 23.575 V` (`3.93 V/cell` for 6S), `current = 0.410 A`, `percentage = 0.460`.
  - **Safety Implication**: `baro_altitude_hold_10s.json` currently sets `min_battery_voltage_v = 14.8 V` (4S threshold). If flying on **6S**, `min_battery_voltage_v` must be raised to `>= 22.2 V` (`6 * 3.70 V`) after operator confirms actual flight battery cell count and multimeter voltage accuracy.
- **Telemetry Logger Stream Verification (`hover_characterization_logger.py`)**:
  - Verified all 6 streams populated at `20 Hz` (`121` samples in `6 s`, `COMMAND_TRANSMISSION_ENABLED = False`, zero publishers): `/mavros/state`, `/mavros/battery`, `/mavros/rc/in`, `/mavros/local_position/pose`, `/mavros/local_position/velocity_local`, `/mavros/extended_state`.
- **Supervised Physical Characterization Checklist (Operator)**:
  - [ ] Confirm actual flight battery (`4S` vs `6S`) and cross-check `/mavros/battery` voltage against a calibrated multimeter.
  - [ ] Confirm netted / soft-tethered indoor containment area with clear `1.0 m` visual height marker.
  - [ ] Confirm pilot CH5 `MANUAL` / `AUTO.LAND` takeover readiness and CH6 `ARM`/`DISARM` operation.
  - [ ] Power on RC transmitter (`RSSI > 0`), start `hover_characterization_logger.py --duration 30.0`, and perform a brief supervised `MANUAL` hover (`10–20 cm`, `3–5 s`) to log actual hover throttle (`CH3`) and loaded battery sag (do **not** unlock `COMMAND_TRANSMISSION_ENABLED`).

## 24. Confirmed 6S Battery Architecture & Propulsion Compatibility Review

- **Outdated 4S Assumptions Corrected**:
  - Updated `baro_altitude_hold_10s.json`, `physical_altitude_hold_60s.json`, and `position_hold_3d_1m.json` to `expected_battery_cells = 6`, `min_battery_voltage_v = 21.6`, `max_battery_voltage_v = 25.5` (while keeping `sitl_baro_altitude_hold_10s.json` isolated in `ROS_DOMAIN_ID=76`).
  - Updated `check_physical_readiness()` (`physical_altitude_control.py`), `load_baro_v1_config()` (`autonomous_flight_v1.py`), and `summarize_hover_samples()` (`hover_characterization_logger.py`) to enforce `[21.6 V, 25.5 V]` and reject 4S/overvoltage configurations.
- **Battery Protection Engineering Basis**:
  - YARI PX4 parameters: `BAT1_N_CELLS = 6`, `BAT1_V_CHARGED = 4.20 V/cell` (`25.2 V`), `BAT1_V_EMPTY = 3.70 V/cell` (`22.2 V`), `BAT_LOW_THR = 0.15`, `BAT_CRIT_THR = 0.10`, `BAT_EMERGEN_THR = 0.05`, `COM_LOW_BAT_ACT = 2`.
  - Companion `min_battery_voltage_v = 21.6 V` (`3.60 V/cell` loaded) provides `0.6 V` transient sag margin below `22.2 V` resting empty while rejecting any `4S` pack (`<= 16.8 V`); `max_battery_voltage_v = 25.5 V` rejects overvoltage.
- **Propulsion & Power Hardware 6S Compatibility**:
  - **NOT VERIFIED**: Motor, ESC, PDB, power module, and BEC `6S (25.2 V)` voltage ratings are not recorded in repository documentation and must be physically inspected/confirmed before arming or spinning motors.
- **Automated Tests**: **`102 passed in 1.91s`** (`px4_flight_tests/tests/`), including `test_6s_battery_protection_rejects_4s_and_overvoltage`.
- **Updated Physical GO / NO-GO**: **NO-GO for Physical Autonomous Flight** (`COMMAND_TRANSMISSION_ENABLED = False`).

## 25. Physical Hardware Compatibility & Final Readiness Verification

- **Repository Hardware Inventory Audit**:
  - Searched all repository files, `docs/`, and `px4_flight_tests/`. **No BOM or manufacturer part numbers** exist in project records for motors, ESCs, PDB, power module, BEC/voltage regulators, or exact 6S battery pack model/C-rating.
  - **6S (`25.2 V` max) Compatibility Matrix**:
    - Flight Controller (`YARI FMU v6X.x`, `PX4 v1.17.0`, `BAT1_N_CELLS=6`): **Configured for 6S** (powered via power module/USB; **NOT** direct 6S VBAT).
    - Motors, ESCs, PDB, Power Module, 5V/BEC regulators, Propellers: **NOT VERIFIED** (requires operator label/datasheet inspection to confirm `>= 6S / 25.2 V` rating).
- **Voltage Sensing & Protection Audit**:
  - Live `hover_characterization_logger.py` (`hover_char_20261228_071721.json`): `101` samples at `20 Hz`, `23.525 V` (`battery_voltage_in_6s_range = True`), `0.41 A`, `COMMAND_TRANSMISSION_ENABLED = False`.
  - Independent multimeter cross-check of `23.525 V`: **NOT VERIFIED** (operator measurement required).
  - Companion `[21.6 V, 25.5 V]` range aligns with PX4 `BAT1_V_CHARGED=4.20 V/cell` (`25.2 V`) and `BAT1_V_EMPTY=3.70 V/cell` (`22.2 V`), providing `0.6 V` loaded sag margin while rejecting `4S` (`<= 16.8 V`) and overvoltage (`> 25.5 V`).
- **Operator Physical Confirmation Checklist (Remaining Before Flight)**:
  - [ ] Inspect and record exact model + `>= 6S (25.2 V)` rating for motors, ESCs, PDB, power module, and BECs.
  - [ ] Cross-check `/mavros/battery` (`23.525 V`) with a calibrated multimeter on the 6S pack.
  - [ ] Run `hover_characterization_logger.py --duration 30.0` during a brief supervised tethered `MANUAL` hover (`10–20 cm`, `3–5 s`) inside a netted indoor area with a `1.0 m` visual height reference and CH5 `MANUAL`/`AUTO.LAND` pilot takeover readiness.
  - [ ] Complete human safety sign-off before unlocking `COMMAND_TRANSMISSION_ENABLED`.

## 26. Confirmed Hardware Inventory & 6S Power-Distribution Audit

- **Confirmed Components & Manufacturer References**:
  - **Motors**: `4 × T-Motor MN3110 700KV` ([T-Motor MN3110](https://store.tmotor.com/product/mn3110-motor-navigator-type.html)) — officially rated **3S–6S LiPo**, **21 A continuous (180 s)**, **466 W** per motor.
  - **PDB**: `3S–6S` PDB with XT60 input / `6 × XT30` outputs (likely **SwiftWing PDB-02-XT60-6XT30**, [SwiftWing Datasheet v1.2](https://swiftwingtech.io/downloads/datasheets/swiftwing-pdb-02-xt60-6xt30-power-distribution-board-datasheet-v1-2.pdf)) — **3S–6S** input, **~60 A typical XT60 input**, **no integrated voltage regulation**.
  - **ESCs**: `4 × 30A ESCs` (exact manufacturer/model pending).
  - **Battery & FCU**: `6S LiPo` (`BAT1_N_CELLS=6`, `23.525 V` observed), `YARI FMU v6X.x`.
- **Voltage vs. System Compatibility**:
  - Motors and PDB are **6S voltage-compatible** (`25.2 V`), but **complete propulsion-system compatibility is NOT VERIFIED**:
    1. **PDB Current Margin**: Combined 4-motor continuous rating (`4 × 21 A = 84 A`) exceeds the PDB's `~60 A` typical XT60 input rating (`15 A/motor` ceiling at `60 A` total), requiring under-load current monitoring during supervised hover characterization.
    2. **Pending Specs**: Exact `30A` ESC 6S voltage rating, external BEC/5V regulator ratings, power module rating, propeller size/pitch, and battery C-rating remain **NOT VERIFIED**.
- **Physical GO / NO-GO**: **NO-GO for Physical Autonomous Flight** (`COMMAND_TRANSMISSION_ENABLED = False`).

## 27. Final Physical Integration Preparation & Unified Pi Workflow

- **Raspberry Pi Startup Audit**: No pre-existing `systemd` auto-start services (`nidar`/`mavros`) are installed. Added a GCS-free startup/shutdown workflow:
  - `px4_flight_tests/scripts/start_v1_mission.sh` (launches MAVROS on `/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00:115200` in `ROS_DOMAIN_ID=0` and runs `autonomous_flight_v1_node.py --mode telemetry-only`; verified live: `240` records at `30 Hz`, `published=0`, `COMMAND_TRANSMISSION_ENABLED=False`).
  - `px4_flight_tests/scripts/stop_v1_mission.sh` (clean shutdown of MAVROS and V1 node).
  - `px4_flight_tests/config/nidar-v1-mission.service` (optional `systemd` template, not installed/enabled automatically).
- **Post-Flight & Telemetry Analysis Utility**:
  - Added `px4_flight_tests/scripts/analyze_v1_mission_log.py` to summarize mission states, altitude min/max, hover timer, thrust min/max, landing/disarm status, and hover-characterization logs.
- **Controller Parameters Requiring Measured Hover Characterization (`baro_altitude_hold_10s.json`)**:
  - `hover_thrust_reference = 0.50` (`hover_thrust_calibrated = false`) — replace with measured `estimated_hover_throttle_norm` from `hover_characterization_logger.py`.
  - `thrust_max = 0.65` — confirm `>= 0.15` headroom above measured 6S hover thrust.
  - `kp_z = 0.25`, `ki_z = 0.02`, `kd_z = 0.15`, `integral_limit = 0.15` — tune/verify after hover thrust is characterized.
  - `min_battery_voltage_v = 21.6` — verify loaded 6S sag stays above `21.6 V`.
- **Concise Operator Readiness Checklist (Before Any Supervised Physical Flight)**:
  1. Verify `30A` ESC, BEC, power module, propeller, and 6S battery C-rating specs (`NOT VERIFIED`) and cross-check `23.525 V` with a multimeter.
  2. Prepare netted/soft-tethered indoor containment with `1.0 m` physical height marker and pilot CH5 (`MANUAL` / `AUTO.LAND`) + CH6 (`ARM` / `DISARM`) readiness.
  3. Run `hover_characterization_logger.py --duration 30.0` during a brief supervised tethered `MANUAL` hover (`10–20 cm`, `3–5 s`) to measure hover throttle and loaded current/voltage (monitoring `~60 A` PDB rating).
  4. Obtain explicit human safety approval before unlocking `COMMAND_TRANSMISSION_ENABLED`.

## 28. Props-Off CH6 RC Arming & Disarming Verification

- **Evidence Log**: `px4_flight_tests/logs/rc_arm_disarm_20261228.json` (`484` RC samples, `battery = 23.44 V`, `COMMAND_TRANSMISSION_ENABLED = False`, `supervisor_active = False`, propellers removed).
- **Observed CH6 PWM**: `900–901 us` (DISARM) -> `2100–2101 us` (ARM) -> `900–901 us` (DISARM) in `MANUAL` mode.
- **Arming Result**: **DENIED by PX4** (`armed` remained `False` throughout; final state `connected=True, armed=False, mode=MANUAL`).
- **Exact Denial Evidence**:
  - MAVROS logged PX4 `EVENT 133277` (`commander_arm_denied_resolve_failures`: *"Arming denied: Resolve system health failures first"*).
  - `/mavros/sys_status` (`sensors_enabled=0x0201400f`, `sensors_health=0x0321883f`) showed `3D_GYRO`, `3D_ACCEL`, `3D_MAG`, `ABS_PRESSURE`, `RC_RECEIVER`, `BATTERY` all `OK`, and `bit 14 (XY_POS_CTRL)` `UNHEALTHY` (indoor no-GPS). Inspect QGroundControl Health/Arming status to identify the specific `HealthAndArmingChecks` failure without bypassing arming checks.
- **Assessment**: **FAIL** (CH6 RC input verified `900 / 2101 us`, but physical FC arming was denied by PX4 system health check).

## 29. Supervised Props-Off Software 3 s Arm/Disarm Bench Test (PASS)

- **Utility**: `px4_flight_tests/scripts/physical_bench_arm_disarm.py` (reuses `BenchArmDisarmSupervisor`; requires `--confirm-props-off-and-secured`, rejects `ROS_DOMAIN_ID=76`, verifies PX4 `1.17.0` identity, `MANUAL`, `ON_GROUND`, 6S `[21.6, 25.5] V`, vertical estimator, and `COMMAND_TRANSMISSION_ENABLED=False`).
- **Evidence Log**: `px4_flight_tests/logs/physical_bench_arm_disarm_20261228_084937.json` (with QGC connected over UDP `10.7.18.6:14550`, clearing `EVENT 6801787`).
- **Results**:
  - **Arming**: Accepted (`ARM` ack `success=True, result=0`).
  - **Timed Hold**: `3.000 s` (`ARMED_HOLD` timer started only after `armed=True` was confirmed).
  - **Disarming**: Accepted (`DISARM` ack `success=True, result=0`), `final_bench_state = COMPLETE`.
  - **Final FCU State**: `connected=True, armed=False, mode=MANUAL`, `command_transmission_enabled=False`.
- **Automated Tests**: **`107 passed`** (`px4_flight_tests/tests/`).

## 30. Physical Hover Characterization Preparation & Controller Audit

- **Telemetry Logger Readiness (`px4_flight_tests/scripts/hover_characterization_logger.py`)**:
  - Read-only 20 Hz logger (`COMMAND_TRANSMISSION_ENABLED = False`, zero setpoint publishers, zero arming/mode clients) recording `/mavros/state`, `/mavros/battery` (voltage, current), `/mavros/rc/in` (`ch3_pwm`, `ch3_norm`), `/mavros/vfr_hud` (`vfr_hud_throttle`), `/mavros/setpoint_raw/target_attitude` (`px4_target_thrust`), `/mavros/local_position/pose` (`z_m`, `roll_deg`, `pitch_deg`, `yaw_deg`), `/mavros/local_position/velocity_local` (`vz_m_s`), `/mavros/extended_state` (`landed_state`), and `/mavros/estimator_status` (`estimator_healthy`), plus per-topic `ages_s` and `telemetry_fresh`.
  - `summarize_hover_samples()` explicitly distinguishes normalized RC throttle stick input (`ch3_norm`) from PX4 collective thrust (`px4_target_thrust` / `vfr_hud_throttle`), excludes disarmed, ground-contact (`landed_state != 2`), high-tilt (`> 10 deg`), stale, and unhealthy-estimator samples, and requires `>= 40` valid stable airborne samples (`>= 2.0 s` at 20 Hz) before flagging `sufficient_evidence_for_hover_estimate = True`.
- **Physical Controller Audit (`baro_altitude_hold_10s.json` & `physical_altitude_control.py`)**:
  - `hover_thrust_reference = 0.50` (`hover_thrust_calibrated = false`): uncalibrated placeholder; requires measured 6S hover thrust.
  - `MPC_THR_HOVER`: PX4 internal hover-thrust parameter (unused by `SET_ATTITUDE_TARGET` direct thrust path, used by PX4 `ALTCTL`/`AUTO.LAND`).
  - `thrust_max = 0.65`, `thrust_min = 0.12`, `max_thrust_slew_rate_per_s = 0.25`: verify `thrust_max` provides `>= 0.15` headroom above measured 6S hover thrust.
  - Vertical PID (`kp_z = 0.25`, `ki_z = 0.02`, `kd_z = 0.15`, `integral_limit = 0.15`): verify/tune after 6S hover thrust is measured.
  - Battery protection (`6S`, `[21.6 V, 25.5 V]`, `battery_timeout_s = 4.0`): verify loaded 6S sag stays `> 21.6 V` and current stays within the PDB `~60 A` XT60 rating.
  - Readiness gates (`check_physical_readiness()`, `COMMAND_TRANSMISSION_ENABLED = False`, `ROS_DOMAIN_ID != 76`, FCU `1.17.0 / 12 / 2`): active and fail-closed.
- **Supervised Characterization Recording (`hover_char_20261228_091758.json`, `30.0 s` @ `20 Hz`)**:
  - **Recorded Samples**: `601` total (`connected=598`, `mode=MANUAL`, `ch3_pwm=1000`, `px4_target_thrust=0.0`, `battery=23.459–23.462 V`, `current=0.41 A`, `landed_state=1`, `COMMAND_TRANSMISSION_ENABLED=False`).
  - **Airborne / Stable Hover Samples**: `armed=0`, `airborne_sample_count=0`, `hover_sample_count=0`, `sufficient_evidence_for_hover_estimate=False` (the aircraft did not arm or take off during the 30 s window).
  - **Conclusion**: Insufficient evidence to estimate physical hover thrust or under-load 6S battery sag (`hover_thrust_calibrated` remains `false`). Physical autonomous flight remains **NO-GO** until a supervised `MANUAL` hover is recorded with `>= 40` valid airborne samples (`landed_state=2`).

## 31. Hardware-Connected Props-Off Autonomous Mission Dry Run (PASS)

- **Command**: `python3 px4_flight_tests/scripts/autonomous_flight_v1_node.py --mode hardware-dry-run` (`ROS_DOMAIN_ID=0`, `COMMAND_TRANSMISSION_ENABLED=False`, `hover_thrust_calibrated=false`).
- **Evidence Log**: `px4_flight_tests/logs/v1_hardware_dry_run_20261228_101115.json`.
- **Live Physical FCU Telemetry**:
  - `fcu_connected=True`, `armed=False`, `mode=MANUAL`, `identity=1.17.0 (autopilot=12, vehicle_type=2)`.
  - Barometer & estimator: `z_baro_m=2.5876 m`, `vz_baro_m_s=0.0 m/s`, `attitude=True`, `pos_vert_abs=True`, `velocity_vert=True`.
  - Battery & RC: `battery_voltage_v=23.29 V`, `ch5_pwm=1000–1001 us` (`ch5_seen_manual=True`), `physical_supervisor_state=READY`.
- **Simulated Actuator Mission Progression** (`physical_commands_published=0`):
  - `states_visited`: `IDLE -> READY -> AUTO_REQUESTED -> TAKEOFF -> STABILIZE -> HOVER -> LAND -> COMPLETE`.
  - `max_rel_altitude_m=1.0254 m`, `hover_timer_s=10.033 s`, `mission_completed=True`, `restart_prevented=True`, `cancellation_verified=True` (`pilot_rc_takeover:MANUAL`).
- **Automated Tests**: **`109 passed`** (`px4_flight_tests/tests/`). Physical autonomous flight remains **NO-GO** (`COMMAND_TRANSMISSION_ENABLED=False`, `hover_thrust_calibrated=false`).
