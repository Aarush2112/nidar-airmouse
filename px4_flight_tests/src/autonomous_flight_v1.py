"""Autonomous Flight V1 mission state machine, RC AUTO trigger, and telemetry logger.

Reuses physical_altitude_control.py PID, readiness, and hard transmission lock
(COMMAND_TRANSMISSION_ENABLED = False). Supports barometer-only 1.0 m / 10 s hover
with deliberate RC MANUAL -> AUTO initiation, PX4 touchdown + disarm confirmation,
and non-repeating mission completion.
"""

from dataclasses import asdict, dataclass
from enum import Enum
import json
import math
from pathlib import Path

from physical_altitude_control import (
    COMMAND_TRANSMISSION_ENABLED,
    FcuIdentity,
    LANDED_STATE_ON_GROUND,
    LockedSetpointPublisher,
    VerticalThrustController,
    check_physical_readiness,
    is_offboard_mode,
)


class MissionV1State(str, Enum):
    IDLE = "IDLE"
    READY = "READY"
    AUTO_REQUESTED = "AUTO_REQUESTED"
    TAKEOFF = "TAKEOFF"
    STABILIZE = "STABILIZE"
    HOVER = "HOVER"
    LAND = "LAND"
    COMPLETE = "COMPLETE"
    ABORT = "ABORT"


class RcSwitchPosition(str, Enum):
    MANUAL = "MANUAL"
    AUTO = "AUTO"
    LAND = "LAND"
    UNKNOWN = "UNKNOWN"


def classify_ch5_pwm(pwm: int | float | None, cfg: dict) -> RcSwitchPosition:
    """Classify CH5 flight-mode switch PWM into MANUAL / AUTO / LAND / UNKNOWN."""
    if pwm is None or not isinstance(pwm, (int, float)) or not math.isfinite(pwm):
        return RcSwitchPosition.UNKNOWN
    if cfg["rc_manual_pwm_min"] <= pwm <= cfg["rc_manual_pwm_max"]:
        return RcSwitchPosition.MANUAL
    if cfg["rc_auto_pwm_min"] <= pwm <= cfg["rc_auto_pwm_max"]:
        return RcSwitchPosition.AUTO
    if cfg["rc_land_pwm_min"] <= pwm <= cfg["rc_land_pwm_max"]:
        return RcSwitchPosition.LAND
    return RcSwitchPosition.UNKNOWN


def load_baro_v1_config(path: str | Path) -> dict:
    """Load and validate barometer-only V1 mission configuration."""
    cfg = json.loads(Path(path).read_text())
    if cfg.get("profile") != "physical_yari_baro_v1":
        raise ValueError("profile must be physical_yari_baro_v1")
    fcu_url = str(cfg.get("fcu_url", ""))
    if not fcu_url or "127.0.0.1:14540" in fcu_url:
        raise ValueError("physical config must not target SIH loopback endpoint")
    if cfg.get("ros_domain_id") == 76:
        raise ValueError("physical config must not reuse SIH ROS_DOMAIN_ID 76")
    if cfg.get("command_transmission_enabled") is True:
        raise ValueError("command transmission cannot be enabled via configuration")
    if cfg.get("external_lidar_required") is True or cfg.get("tf02_pro_required") is True:
        raise ValueError("baro_v1 profile must not require external LiDAR or TF02-Pro")

    positive_keys = (
        "altitude_target_m", "hover_seconds", "altitude_tolerance_m", "altitude_limit_m",
        "baro_drift_guard_m", "takeoff_speed_m_s", "descent_speed_m_s", "landing_threshold_m",
        "max_vertical_speed_m_s", "settle_speed_m_s", "settle_s", "control_rate_hz",
        "setpoint_rate_hz", "max_control_dt_s", "telemetry_timeout_s", "rc_timeout_s",
        "state_timeout_s", "estimator_timeout_s", "battery_timeout_s", "extended_state_timeout_s",
        "min_battery_voltage_v", "stabilize_timeout_s", "phase_timeout_s", "task_timeout_s",
        "thrust_min", "thrust_max", "max_thrust_slew_rate_per_s", "kp_z", "ki_z", "kd_z",
        "integral_limit",
    )
    for key in positive_keys:
        val = cfg.get(key)
        if type(val) not in (int, float) or not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"{key} must be finite and positive")

    if cfg["altitude_target_m"] > cfg["altitude_limit_m"]:
        raise ValueError("altitude_target_m exceeds altitude_limit_m")
    if not (0.0 < cfg["thrust_min"] < cfg["thrust_max"] <= 1.0):
        raise ValueError("thrust bounds must satisfy 0 < thrust_min < thrust_max <= 1")
    if cfg.get("expected_battery_cells") != 6:
        raise ValueError("physical_yari_baro_v1 requires expected_battery_cells == 6")
    if cfg["min_battery_voltage_v"] < 21.0:
        raise ValueError("min_battery_voltage_v too low for 6S flight battery (must be >= 21.0 V)")
    if cfg.get("max_battery_voltage_v", 0.0) <= cfg["min_battery_voltage_v"]:
        raise ValueError("max_battery_voltage_v must exceed min_battery_voltage_v")
    if cfg["max_control_dt_s"] > cfg["telemetry_timeout_s"]:
        raise ValueError("max_control_dt_s must not exceed telemetry_timeout_s")
    return cfg


def load_sitl_baro_v1_config(path: str | Path) -> dict:
    """Load and validate SITL-only barometer V1 configuration (strictly isolated from physical YARI)."""
    cfg = json.loads(Path(path).read_text())
    if cfg.get("profile") != "sitl_sih_baro_v1":
        raise ValueError("profile must be sitl_sih_baro_v1")
    if cfg.get("ros_domain_id") != 76:
        raise ValueError("SITL config must use ROS_DOMAIN_ID 76")
    if "127.0.0.1:14540" not in str(cfg.get("fcu_url", "")):
        raise ValueError("SITL config must target loopback 127.0.0.1:14540")
    return cfg


@dataclass(frozen=True)
class MissionTelemetryRecord:
    timestamp_s: float
    mission_state: str
    rc_switch_position: str
    px4_flight_mode: str | None
    target_altitude_m: float | None
    rel_altitude_m: float | None
    altitude_error_m: float | None
    vertical_velocity_m_s: float | None
    thrust_output: float | None
    hover_timer_s: float
    estimator_healthy: bool
    comm_healthy: bool
    landed_state: int | None
    abort_reason: str | None
    mission_completed: bool


@dataclass(frozen=True)
class V1StepInput:
    now_s: float
    dt_s: float
    fcu_connected: bool
    armed: bool
    px4_mode: str | None
    identity: FcuIdentity | None
    sample_ages: dict[str, float | None]
    estimator_flags: dict | None
    z_m: float | None
    vz_m_s: float | None
    battery_voltage_v: float | None
    ch5_pwm: int | float | None
    landed_state: int | None
    stop_requested: bool = False
    setpoint_stream_ready: bool = True


class AutonomousFlightV1Supervisor:
    """Single-switch RC-triggered 1.0 m / 10 s barometer-only mission supervisor."""

    def __init__(self, cfg: dict, *, allow_synthetic_eval: bool = False):
        self.cfg = cfg
        self._allow_synthetic_eval = allow_synthetic_eval
        self.ctrl = VerticalThrustController(cfg, allow_synthetic_eval=allow_synthetic_eval)
        self.publisher = LockedSetpointPublisher()

        self.state = MissionV1State.IDLE
        self.abort_reason: str | None = None
        self.mission_completed = False
        self.z_origin_m: float | None = None
        self.z_ref_m: float | None = None
        self.hover_elapsed_s = 0.0
        self.rc_manual_seen = False

        self._prev_rc_pos = RcSwitchPosition.UNKNOWN
        self._soak_since: float | None = None
        self._soak_z: float | None = None
        self._state_entered_s: float | None = None
        self._mission_started_s: float | None = None
        self._stabilize_since: float | None = None
        self._land_settled_since: float | None = None
        self._touchdown_confirmed = False
        self.records: list[MissionTelemetryRecord] = []
        self.events: list[dict] = []

    def _enter(self, now_s: float, new_state: MissionV1State, detail: str | None = None) -> None:
        self.state = new_state
        self._state_entered_s = now_s
        self.events.append({"t": round(now_s, 3), "state": new_state.value, "detail": detail})

    def _abort(self, inp: V1StepInput, rc_pos: RcSwitchPosition, reason: str) -> MissionTelemetryRecord:
        self.ctrl.reset()
        self.abort_reason = reason
        self._enter(inp.now_s, MissionV1State.ABORT, reason)
        return self._record(inp, rc_pos, None, est_ok=False, comm_ok=False)

    def _record(
        self,
        inp: V1StepInput,
        rc_pos: RcSwitchPosition,
        thrust: float | None,
        *,
        est_ok: bool,
        comm_ok: bool,
    ) -> MissionTelemetryRecord:
        rel_alt = (
            inp.z_m - self.z_origin_m
            if (inp.z_m is not None and math.isfinite(inp.z_m) and self.z_origin_m is not None)
            else None
        )
        target_rel = (
            self.z_ref_m - self.z_origin_m
            if (self.z_ref_m is not None and self.z_origin_m is not None)
            else None
        )
        err = (target_rel - rel_alt) if (target_rel is not None and rel_alt is not None) else None
        rec = MissionTelemetryRecord(
            timestamp_s=round(inp.now_s, 4),
            mission_state=self.state.value,
            rc_switch_position=rc_pos.value,
            px4_flight_mode=inp.px4_mode,
            target_altitude_m=round(target_rel, 4) if target_rel is not None else None,
            rel_altitude_m=round(rel_alt, 4) if rel_alt is not None else None,
            altitude_error_m=round(err, 4) if err is not None else None,
            vertical_velocity_m_s=round(inp.vz_m_s, 4) if (inp.vz_m_s is not None and math.isfinite(inp.vz_m_s)) else None,
            thrust_output=round(thrust, 4) if thrust is not None else None,
            hover_timer_s=round(self.hover_elapsed_s, 3),
            estimator_healthy=est_ok,
            comm_healthy=comm_ok,
            landed_state=inp.landed_state,
            abort_reason=self.abort_reason,
            mission_completed=self.mission_completed,
        )
        self.records.append(rec)
        return rec

    def _timeouts(self) -> dict[str, float]:
        return {
            "state": float(self.cfg["state_timeout_s"]),
            "pose": float(self.cfg["telemetry_timeout_s"]),
            "velocity": float(self.cfg["telemetry_timeout_s"]),
            "estimator": float(self.cfg["estimator_timeout_s"]),
            "battery": float(self.cfg["battery_timeout_s"]),
            "extended_state": float(self.cfg["extended_state_timeout_s"]),
        }

    def step(self, inp: V1StepInput) -> MissionTelemetryRecord:
        rc_pos = classify_ch5_pwm(inp.ch5_pwm, self.cfg)
        rc_age = inp.sample_ages.get("rc")
        rc_fresh = rc_age is not None and math.isfinite(rc_age) and 0.0 <= rc_age <= self.cfg["rc_timeout_s"]

        if self.state == MissionV1State.COMPLETE:
            # Never auto-repeat; require deliberate MANUAL reset + new cycle.
            if rc_pos == RcSwitchPosition.MANUAL:
                self.rc_manual_seen = True
            self._prev_rc_pos = rc_pos
            return self._record(inp, rc_pos, None, est_ok=True, comm_ok=inp.fcu_connected)

        if self.state == MissionV1State.ABORT:
            self._prev_rc_pos = rc_pos
            return self._record(inp, rc_pos, None, est_ok=False, comm_ok=inp.fcu_connected)

        if inp.stop_requested:
            return self._abort(inp, rc_pos, "operator_interrupt_signal")

        if not math.isfinite(inp.dt_s) or inp.dt_s <= 0.0 or inp.dt_s > self.cfg["max_control_dt_s"]:
            return self._abort(inp, rc_pos, f"control_loop_dt_stall:{inp.dt_s:.3f}s")

        in_ground_wait = self.state in (MissionV1State.IDLE, MissionV1State.READY)
        reasons = check_physical_readiness(
            fcu_connected=inp.fcu_connected,
            armed=inp.armed,
            mode=inp.px4_mode,
            identity=inp.identity,
            expected_firmware=self.cfg["expected_firmware_version"],
            expected_autopilot=int(self.cfg["expected_autopilot"]),
            expected_vehicle_type=int(self.cfg["expected_vehicle_type"]),
            sample_ages=inp.sample_ages,
            timeouts=self._timeouts(),
            estimator_flags=inp.estimator_flags,
            z_value=inp.z_m,
            vz_value=inp.vz_m_s,
            battery_voltage_v=inp.battery_voltage_v,
            min_battery_voltage_v=float(self.cfg["min_battery_voltage_v"]),
            max_battery_voltage_v=self.cfg.get("max_battery_voltage_v"),
            require_disarmed=False,
        )
        comm_ok = inp.fcu_connected and rc_fresh
        est_ok = not any("estimator" in r or "non-finite" in r for r in reasons)

        if not rc_fresh or rc_pos == RcSwitchPosition.UNKNOWN:
            if not in_ground_wait:
                return self._abort(inp, rc_pos, "rc_signal_lost_or_invalid")
            self._prev_rc_pos = rc_pos
            return self._record(inp, rc_pos, None, est_ok=est_ok, comm_ok=False)

        if reasons:
            if not in_ground_wait:
                return self._abort(inp, rc_pos, "; ".join(reasons))
            self.state = MissionV1State.IDLE
            self._soak_since = None
            self._prev_rc_pos = rc_pos
            return self._record(inp, rc_pos, None, est_ok=est_ok, comm_ok=comm_ok)

        # IDLE -> READY: capture stationary ground barometer origin; require MANUAL first.
        if self.state == MissionV1State.IDLE:
            if rc_pos == RcSwitchPosition.MANUAL:
                self.rc_manual_seen = True
            # Prevent mission if controller starts while vehicle is already airborne/armed in OFFBOARD.
            if inp.armed and is_offboard_mode(inp.px4_mode):
                return self._abort(inp, rc_pos, "controller_started_during_active_offboard_flight")
            if abs(inp.vz_m_s) <= self.cfg["settle_speed_m_s"]:
                if self._soak_since is None or abs(inp.z_m - self._soak_z) > 0.10:
                    self._soak_since, self._soak_z = inp.now_s, inp.z_m
                elif inp.now_s - self._soak_since >= self.cfg["settle_s"] and self.rc_manual_seen:
                    self.z_origin_m = inp.z_m
                    self.z_ref_m = inp.z_m
                    self._enter(inp.now_s, MissionV1State.READY, f"z_origin={inp.z_m:.3f}")
            else:
                self._soak_since = None
            self._prev_rc_pos = rc_pos
            return self._record(inp, rc_pos, None, est_ok=True, comm_ok=True)

        # READY: wait for manual arming + deliberate MANUAL -> AUTO transition.
        if self.state == MissionV1State.READY:
            if rc_pos == RcSwitchPosition.MANUAL:
                self.rc_manual_seen = True
            # Refresh stationary ground origin while disarmed to absorb barometer drift.
            if not inp.armed and abs(inp.vz_m_s) <= self.cfg["settle_speed_m_s"]:
                if abs(inp.z_m - self.z_origin_m) <= self.cfg["baro_drift_guard_m"]:
                    self.z_origin_m = inp.z_m
                    self.z_ref_m = inp.z_m
                else:
                    return self._abort(inp, rc_pos, "baro_ground_drift_guard_exceeded")

            deliberate_auto_edge = (
                self._prev_rc_pos == RcSwitchPosition.MANUAL
                and rc_pos == RcSwitchPosition.AUTO
                and self.rc_manual_seen
                and not self.mission_completed
            )
            if deliberate_auto_edge:
                if not inp.armed:
                    # Reject mission initiation while disarmed; require returning to MANUAL.
                    self.rc_manual_seen = False
                    self._prev_rc_pos = rc_pos
                    return self._record(inp, rc_pos, None, est_ok=True, comm_ok=True)
                self._mission_started_s = inp.now_s
                self._enter(inp.now_s, MissionV1State.AUTO_REQUESTED, "deliberate_rc_manual_to_auto")
            self._prev_rc_pos = rc_pos
            return self._record(inp, rc_pos, None, est_ok=True, comm_ok=True)

        # Active mission states (AUTO_REQUESTED .. LAND): enforce pilot takeover & timeouts.
        if rc_pos != RcSwitchPosition.AUTO:
            return self._abort(inp, rc_pos, f"pilot_rc_takeover:{rc_pos.value}")
        if self._mission_started_s is not None and inp.now_s - self._mission_started_s > self.cfg["task_timeout_s"]:
            return self._abort(inp, rc_pos, f"mission_timeout_in_{self.state.value}")

        if self.state == MissionV1State.AUTO_REQUESTED:
            if not inp.armed:
                return self._abort(inp, rc_pos, "unexpected_disarm_before_takeoff")
            if not inp.setpoint_stream_ready:
                return self._abort(inp, rc_pos, "offboard_setpoint_stream_not_ready")
            if is_offboard_mode(inp.px4_mode):
                self._enter(inp.now_s, MissionV1State.TAKEOFF, "offboard_active_takeoff_start")
            elif inp.now_s - self._state_entered_s > 3.0:
                return self._abort(inp, rc_pos, f"offboard_mode_entry_timeout:{inp.px4_mode}")
            self._prev_rc_pos = rc_pos
            return self._record(inp, rc_pos, None, est_ok=True, comm_ok=True)

        # In-flight checks for TAKEOFF, STABILIZE, HOVER, LAND
        if self.state != MissionV1State.LAND and not inp.armed:
            return self._abort(inp, rc_pos, f"unexpected_disarm_in_{self.state.value}")
        if self.state != MissionV1State.LAND and not is_offboard_mode(inp.px4_mode):
            return self._abort(inp, rc_pos, f"unexpected_mode_change:{inp.px4_mode}")

        z_rel = inp.z_m - self.z_origin_m
        # During PX4-managed AUTO.LAND, negative barometer drift below takeoff origin is expected.
        if z_rel > self.cfg["altitude_limit_m"]:
            return self._abort(inp, rc_pos, f"altitude_envelope_breach:z_rel={z_rel:.3f}")
        if self.state != MissionV1State.LAND and z_rel < -0.35:
            return self._abort(inp, rc_pos, f"altitude_envelope_breach:z_rel={z_rel:.3f}")
        if abs(inp.vz_m_s) > self.cfg["max_vertical_speed_m_s"]:
            return self._abort(inp, rc_pos, f"vertical_speed_limit_breach:vz={inp.vz_m_s:.3f}")

        target_abs = self.z_origin_m + self.cfg["altitude_target_m"]
        tol = self.cfg["altitude_tolerance_m"]

        if self.state == MissionV1State.TAKEOFF:
            self.z_ref_m = min(target_abs, self.z_ref_m + self.cfg["takeoff_speed_m_s"] * inp.dt_s)
            if abs(inp.z_m - target_abs) <= tol:
                self._stabilize_since = None
                self._enter(inp.now_s, MissionV1State.STABILIZE, f"z_rel={z_rel:.3f}")
            elif inp.now_s - self._state_entered_s > self.cfg["phase_timeout_s"]:
                return self._abort(inp, rc_pos, "takeoff_phase_timeout")

        elif self.state == MissionV1State.STABILIZE:
            self.z_ref_m = target_abs
            if abs(inp.z_m - target_abs) <= tol and abs(inp.vz_m_s) <= self.cfg["settle_speed_m_s"]:
                if self._stabilize_since is None:
                    self._stabilize_since = inp.now_s
                elif inp.now_s - self._stabilize_since >= self.cfg["settle_s"]:
                    self.hover_elapsed_s = 0.0
                    self._enter(inp.now_s, MissionV1State.HOVER, f"stabilized_z_rel={z_rel:.3f}")
            else:
                self._stabilize_since = None
                if inp.now_s - self._state_entered_s > self.cfg["stabilize_timeout_s"]:
                    return self._abort(inp, rc_pos, "failed_to_stabilize_at_target")

        elif self.state == MissionV1State.HOVER:
            self.z_ref_m = target_abs
            if abs(inp.z_m - target_abs) > tol:
                # Never falsely advance hover timer outside tolerance; abort if drift persists or exceeds tolerance.
                return self._abort(inp, rc_pos, f"hover_tolerance_violated:z_rel={z_rel:.3f}")
            self.hover_elapsed_s += inp.dt_s
            if self.hover_elapsed_s >= self.cfg["hover_seconds"]:
                self._land_settled_since = None
                self._touchdown_confirmed = False
                self._enter(inp.now_s, MissionV1State.LAND, f"hover_complete:{self.hover_elapsed_s:.2f}s")

        elif self.state == MissionV1State.LAND:
            # Ramp below z_origin_m so thrust drops cleanly to thrust_min on ground contact for PX4 land_detector.
            self.z_ref_m = max(self.z_origin_m - 0.6, self.z_ref_m - self.cfg["descent_speed_m_s"] * inp.dt_s)
            ext_age = inp.sample_ages.get("extended_state")
            ext_fresh = ext_age is not None and math.isfinite(ext_age) and 0.0 <= ext_age <= self.cfg["extended_state_timeout_s"]
            if ext_fresh and inp.landed_state == LANDED_STATE_ON_GROUND and z_rel <= self.cfg["landing_threshold_m"]:
                self._touchdown_confirmed = True
            if self._touchdown_confirmed and not inp.armed:
                self.mission_completed = True
                self.rc_manual_seen = False  # Require returning to MANUAL before any future mission.
                self.ctrl.reset()
                self._enter(inp.now_s, MissionV1State.COMPLETE, f"touchdown_and_px4_disarm_confirmed:z_rel={z_rel:.3f}")
                self._prev_rc_pos = rc_pos
                return self._record(inp, rc_pos, None, est_ok=True, comm_ok=True)
            if inp.now_s - self._state_entered_s > self.cfg["phase_timeout_s"]:
                return self._abort(inp, rc_pos, "landing_or_disarm_confirmation_timeout")

        out = self.ctrl.compute(
            z_target_m=self.z_ref_m,
            z_current_m=inp.z_m,
            vz_current_m_s=inp.vz_m_s,
            dt_s=inp.dt_s,
            telemetry_fresh=True,
        )
        self.publisher.publish(None, out)
        self._prev_rc_pos = rc_pos
        return self._record(inp, rc_pos, out.thrust, est_ok=True, comm_ok=True)


def run_v1_simulation(cfg_path: str | Path) -> dict:
    """Execute complete V1 mission in closed-loop vertical simulation (locked, zero publishes)."""
    cfg = load_baro_v1_config(cfg_path)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    dt_s = 1.0 / float(cfg["control_rate_hz"])
    now = 100.0
    z = 0.0
    vz = 0.0
    hover_ref = float(cfg["hover_thrust_reference"])
    ident = FcuIdentity(cfg["expected_firmware_version"], int(cfg["expected_autopilot"]), int(cfg["expected_vehicle_type"]), 1, 1)

    landed_timer = 0.0
    for step_idx in range(1800):  # up to 60 s
        now += dt_s
        ages = {"state": 0.05, "pose": 0.03, "velocity": 0.03, "estimator": 0.05, "battery": 0.1, "extended_state": 0.05, "rc": 0.05}
        flags = {"attitude_status_flag": True, "pos_vert_abs_status_flag": True, "velocity_vert_status_flag": True}

        # Scripted pilot sequence: MANUAL disarmed -> soak -> manual arm -> CH5 AUTO -> PX4 auto-disarm after 2s on ground
        if sup.state == MissionV1State.IDLE:
            ch5, armed, mode = 1000, False, "MANUAL"
        elif sup.state == MissionV1State.READY and step_idx < 35:
            ch5, armed, mode = 1000, True, "MANUAL"
        elif sup.state == MissionV1State.READY:
            ch5, armed, mode = 1500, True, "OFFBOARD"
        elif sup.state in (MissionV1State.COMPLETE, MissionV1State.ABORT):
            ch5, armed, mode = 1500, False, "AUTO.LAND"
        else:
            if sup.state == MissionV1State.LAND and z <= 0.05:
                landed_timer += dt_s
                armed = landed_timer < 2.0
            else:
                armed = True
            ch5, mode = 1500, "OFFBOARD"

        rec = sup.step(V1StepInput(
            now_s=now, dt_s=dt_s, fcu_connected=True, armed=armed, px4_mode=mode,
            identity=ident, sample_ages=ages, estimator_flags=flags,
            z_m=z, vz_m_s=vz, battery_voltage_v=23.6, ch5_pwm=ch5,
            landed_state=LANDED_STATE_ON_GROUND if z <= 0.05 else 2,
        ))

        if sup.state in (MissionV1State.COMPLETE, MissionV1State.ABORT):
            break
        if rec.thrust_output is not None:
            az = 12.0 * (rec.thrust_output - hover_ref) - 1.2 * vz
            vz += az * dt_s
            z = max(0.0, z + vz * dt_s)
            if z == 0.0 and vz < 0.0:
                vz = 0.0

    alts = [r.rel_altitude_m for r in sup.records if r.rel_altitude_m is not None]
    return {
        "final_state": sup.state.value,
        "mission_completed": sup.mission_completed,
        "abort_reason": sup.abort_reason,
        "hover_timer_s": round(sup.hover_elapsed_s, 3),
        "max_rel_altitude_m": max(alts) if alts else None,
        "published_count": sup.publisher.published_count,
        "suppressed_count": sup.publisher.suppressed_count,
        "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
        "events": sup.events,
        "record_count": len(sup.records),
        "last_record": asdict(sup.records[-1]) if sup.records else None,
    }
