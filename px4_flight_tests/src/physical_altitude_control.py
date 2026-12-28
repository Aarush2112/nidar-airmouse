"""Pure-Python physical YARI altitude-only control, readiness, and state logic.

This module is strictly decoupled from SIH simulation modules and enforces a
non-configurable command-transmission safety lock (COMMAND_TRANSMISSION_ENABLED = False).
"""

from dataclasses import dataclass
import json
import math
from pathlib import Path

# Hardcoded safety lock: cannot be enabled via JSON config or CLI arguments.
COMMAND_TRANSMISSION_ENABLED = False

IGNORE_ROLL_RATE = 1
IGNORE_PITCH_RATE = 2
IGNORE_YAW_RATE = 4
ATTITUDE_THRUST_TYPE_MASK = IGNORE_ROLL_RATE | IGNORE_PITCH_RATE | IGNORE_YAW_RATE  # 7

PX4_OFFBOARD_CUSTOM_MODE = 6 << 16
PX4_MANUAL_CUSTOM_MODE = 1 << 16
PX4_AUTO_LOITER_CUSTOM_MODE = (3 << 24) | (4 << 16)

LANDED_STATE_UNDEFINED = 0
LANDED_STATE_ON_GROUND = 1
LANDED_STATE_IN_AIR = 2
LANDED_STATE_TAKEOFF = 3
LANDED_STATE_LANDING = 4


def is_offboard_mode(mode: str | None) -> bool:
    return mode in ("OFFBOARD", f"CMODE({PX4_OFFBOARD_CUSTOM_MODE})")


def is_allowed_preflight_mode(mode: str | None) -> bool:
    return mode in (
        "MANUAL",
        f"CMODE({PX4_MANUAL_CUSTOM_MODE})",
        "AUTO.LOITER",
        f"CMODE({PX4_AUTO_LOITER_CUSTOM_MODE})",
    )


def load_physical_config(path: str | Path) -> dict:
    """Load and validate physical YARI altitude-hold configuration."""
    cfg = json.loads(Path(path).read_text())
    if cfg.get("profile") != "physical_yari_altitude_only":
        raise ValueError("profile must be physical_yari_altitude_only")
    fcu_url = str(cfg.get("fcu_url", ""))
    if not fcu_url or "127.0.0.1:14540" in fcu_url:
        raise ValueError("physical config must not target SIH loopback endpoint")
    if cfg.get("ros_domain_id") == 76:
        raise ValueError("physical config must not reuse SIH ROS_DOMAIN_ID 76")
    if cfg.get("command_transmission_enabled") is True:
        raise ValueError("command transmission cannot be enabled via configuration")

    positive_keys = (
        "altitude_target_m", "hover_seconds", "altitude_tolerance_m", "altitude_limit_m",
        "takeoff_speed_m_s", "descent_speed_m_s", "landing_threshold_m",
        "max_vertical_speed_m_s", "settle_speed_m_s", "settle_s",
        "control_rate_hz", "setpoint_rate_hz", "max_control_dt_s",
        "telemetry_timeout_s", "state_timeout_s", "estimator_timeout_s",
        "battery_timeout_s", "extended_state_timeout_s", "min_battery_voltage_v",
        "phase_timeout_s", "task_timeout_s", "thrust_min", "thrust_max",
        "max_thrust_slew_rate_per_s", "kp_z", "ki_z", "kd_z", "integral_limit",
    )
    for k in positive_keys:
        v = cfg.get(k)
        if type(v) not in (int, float) or not math.isfinite(v) or v <= 0:
            raise ValueError(f"{k} must be finite and positive")

    if cfg["altitude_target_m"] > cfg["altitude_limit_m"]:
        raise ValueError("altitude_target_m exceeds altitude_limit_m")
    if not (0.0 < cfg["thrust_min"] < cfg["thrust_max"] <= 1.0):
        raise ValueError("thrust bounds must satisfy 0 < thrust_min < thrust_max <= 1")
    if cfg["phase_timeout_s"] < cfg["hover_seconds"] + cfg["settle_s"]:
        raise ValueError("phase_timeout_s too small for hover_seconds + settle_s")
    if cfg["max_control_dt_s"] > cfg["telemetry_timeout_s"]:
        raise ValueError("max_control_dt_s must not exceed telemetry_timeout_s")
    return cfg


def normalize_quaternion(w: float, x: float, y: float, z: float) -> tuple[float, float, float, float]:
    """Validate and normalize quaternion (w, x, y, z)."""
    vals = (w, x, y, z)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals):
        raise ValueError("quaternion contains non-finite values")
    norm = math.sqrt(sum(v * v for v in vals))
    if norm < 1e-6:
        raise ValueError("quaternion norm is near zero")
    return tuple(v / norm for v in vals)


def level_quaternion_from_yaw(yaw_rad: float) -> tuple[float, float, float, float]:
    """Return normalized level quaternion (w, x, y, z) for roll=0, pitch=0, yaw=yaw_rad."""
    if not isinstance(yaw_rad, (int, float)) or not math.isfinite(yaw_rad):
        raise ValueError("yaw_rad must be finite")
    half = 0.5 * yaw_rad
    return normalize_quaternion(math.cos(half), 0.0, 0.0, math.sin(half))


@dataclass(frozen=True)
class AttitudeThrustSetpoint:
    """Validated SET_ATTITUDE_TARGET payload (scalar collective thrust, body rates ignored)."""

    q_wxyz: tuple[float, float, float, float]
    thrust: float
    type_mask: int = ATTITUDE_THRUST_TYPE_MASK

    def __post_init__(self):
        norm_q = normalize_quaternion(*self.q_wxyz)
        object.__setattr__(self, "q_wxyz", norm_q)
        if not isinstance(self.thrust, (int, float)) or not math.isfinite(self.thrust):
            raise ValueError("thrust must be finite")
        if not (0.0 <= self.thrust <= 1.0):
            raise ValueError(f"thrust {self.thrust} outside [0.0, 1.0]")
        if self.type_mask != ATTITUDE_THRUST_TYPE_MASK:
            raise ValueError("type_mask must ignore all body rates (7)")


@dataclass(frozen=True)
class FcuIdentity:
    """Observed FCU identity: heartbeat identity (autopilot/type) + firmware-version identity."""

    firmware_version: str | None
    autopilot: int | None
    vehicle_type: int | None
    sysid: int | None = None
    compid: int | None = None


def verify_fcu_identity(
    identity: FcuIdentity | None,
    *,
    expected_firmware: str,
    expected_autopilot: int,
    expected_vehicle_type: int,
) -> list[str]:
    """Reject missing, unknown, or mismatched heartbeat/firmware FCU identity."""
    if identity is None:
        return ["FCU identity unavailable (HEARTBEAT/AUTOPILOT_VERSION not received)"]
    reasons: list[str] = []
    if identity.firmware_version is None:
        reasons.append("FCU firmware version unavailable (AUTOPILOT_VERSION not received)")
    elif identity.firmware_version != expected_firmware:
        reasons.append(f"firmware mismatch: got {identity.firmware_version}, expected {expected_firmware}")
    if identity.autopilot != expected_autopilot:
        reasons.append(f"autopilot mismatch: got {identity.autopilot}, expected {expected_autopilot}")
    if identity.vehicle_type != expected_vehicle_type:
        reasons.append(f"vehicle_type mismatch: got {identity.vehicle_type}, expected {expected_vehicle_type}")
    return reasons


def vertical_estimator_invalid(flags: dict | None) -> bool:
    """Check attitude and vertical estimator flags only (no horizontal EKF dependency)."""
    if not flags:
        return True
    required = ("attitude_status_flag", "pos_vert_abs_status_flag", "velocity_vert_status_flag")
    return not all(flags.get(k) is True for k in required)


def check_physical_readiness(
    *,
    fcu_connected: bool,
    armed: bool,
    mode: str | None,
    identity: FcuIdentity | None,
    expected_firmware: str,
    expected_autopilot: int,
    expected_vehicle_type: int,
    sample_ages: dict[str, float | None],
    timeouts: dict[str, float],
    estimator_flags: dict | None,
    z_value: float | None,
    vz_value: float | None,
    battery_voltage_v: float | None,
    min_battery_voltage_v: float,
    max_battery_voltage_v: float | None = None,
    require_disarmed: bool = True,
) -> list[str]:
    """Fail-closed readiness check for physical YARI altitude-only operation."""
    reasons: list[str] = []
    if not fcu_connected:
        reasons.append("FCU disconnected")
    if require_disarmed and armed:
        reasons.append("vehicle must be disarmed at preflight")
    if require_disarmed and not is_allowed_preflight_mode(mode):
        reasons.append(f"unexpected preflight mode {mode}")

    reasons.extend(
        verify_fcu_identity(
            identity,
            expected_firmware=expected_firmware,
            expected_autopilot=expected_autopilot,
            expected_vehicle_type=expected_vehicle_type,
        )
    )

    for name, limit in timeouts.items():
        age = sample_ages.get(name)
        if age is None or not math.isfinite(age) or age < 0 or age > limit:
            reasons.append(f"{name} telemetry missing or stale")

    if vertical_estimator_invalid(estimator_flags):
        reasons.append("attitude or vertical estimator flags invalid")
    if z_value is None or not math.isfinite(z_value):
        reasons.append("vertical position z non-finite")
    if vz_value is None or not math.isfinite(vz_value):
        reasons.append("vertical velocity vz non-finite")
    if battery_voltage_v is None or not math.isfinite(battery_voltage_v) or battery_voltage_v < min_battery_voltage_v:
        reasons.append("battery voltage missing or below minimum")
    elif max_battery_voltage_v is not None and battery_voltage_v > max_battery_voltage_v:
        reasons.append("battery voltage exceeds maximum (cell-count mismatch or overvoltage)")
    return reasons


@dataclass(frozen=True)
class ControlOutput:
    """Fail-closed controller output; thrust is None when command should not be published."""

    should_publish: bool
    transmission_enabled: bool
    thrust: float | None
    error_z_m: float
    saturated: bool
    slew_limited: bool
    reason: str


class VerticalThrustController:
    """Vertical altitude/velocity PID + slew limiter, fail-closed on invalid/stale/stalled input."""

    def __init__(self, cfg: dict, *, allow_synthetic_eval: bool = False):
        self.cfg = cfg
        self._allow_synthetic_eval = allow_synthetic_eval
        self.integral = 0.0
        self.prev_thrust: float | None = None

    def reset(self):
        self.integral = 0.0
        self.prev_thrust = None

    def compute(
        self,
        *,
        z_target_m: float,
        z_current_m: float,
        vz_current_m_s: float,
        dt_s: float,
        telemetry_fresh: bool,
    ) -> ControlOutput:
        if not telemetry_fresh:
            self.reset()
            return ControlOutput(False, False, None, 0.0, False, False, "telemetry timeout: suppress publish")
        if dt_s <= 0 or not all(math.isfinite(v) for v in (z_target_m, z_current_m, vz_current_m_s, dt_s)):
            self.reset()
            return ControlOutput(False, False, None, 0.0, False, False, "invalid inputs: suppress publish")
        if dt_s > self.cfg["max_control_dt_s"]:
            self.reset()
            return ControlOutput(False, False, None, 0.0, False, False, f"timer stall dt_s={dt_s:.3f}s: suppress publish")

        err_z = z_target_m - z_current_m
        hover_ref = float(self.cfg["hover_thrust_reference"])
        p_term = self.cfg["kp_z"] * err_z
        d_term = -self.cfg["kd_z"] * vz_current_m_s

        cand_integral = max(
            -self.cfg["integral_limit"],
            min(self.cfg["integral_limit"], self.integral + err_z * dt_s),
        )
        raw_thrust = hover_ref + p_term + self.cfg["ki_z"] * cand_integral + d_term
        tmin, tmax = self.cfg["thrust_min"], self.cfg["thrust_max"]
        clamped = max(tmin, min(tmax, raw_thrust))
        saturated = clamped != raw_thrust

        if not saturated or (raw_thrust > tmax and err_z < 0) or (raw_thrust < tmin and err_z > 0):
            self.integral = cand_integral

        slew_limited = False
        max_step = self.cfg["max_thrust_slew_rate_per_s"] * dt_s
        if self.prev_thrust is not None:
            delta = clamped - self.prev_thrust
            if abs(delta) > max_step:
                clamped = self.prev_thrust + math.copysign(max_step, delta)
                slew_limited = True
        self.prev_thrust = clamped

        if not COMMAND_TRANSMISSION_ENABLED and not self._allow_synthetic_eval:
            return ControlOutput(False, False, None, err_z, saturated, slew_limited, "command transmission locked")

        return ControlOutput(
            should_publish=True,
            transmission_enabled=COMMAND_TRANSMISSION_ENABLED or self._allow_synthetic_eval,
            thrust=clamped,
            error_z_m=err_z,
            saturated=saturated,
            slew_limited=slew_limited,
            reason="ok" if self.cfg.get("hover_thrust_calibrated") else "synthetic_uncalibrated_hover_ref",
        )


class LockedSetpointPublisher:
    """Independent hard-locked publisher boundary; refuses transmission when locked."""

    def __init__(self, publisher_fn=None):
        self._publisher_fn = publisher_fn
        self.published_count = 0
        self.suppressed_count = 0

    def publish(self, setpoint: AttitudeThrustSetpoint | None, output: ControlOutput) -> bool:
        if not COMMAND_TRANSMISSION_ENABLED or not output.should_publish or output.thrust is None or setpoint is None:
            self.suppressed_count += 1
            return False
        if self._publisher_fn is not None:
            self._publisher_fn(setpoint)
        self.published_count += 1
        return True


class PhysicalAltitudeStateMachine:
    """Supervises origin capture, 1m/60s ramp/hold/descend, touchdown confirmation, and abort gates."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.phase = "preflight"
        self.z_origin: float | None = None
        self.z_ref: float | None = None
        self.soak_since: float | None = None
        self.soak_z: float | None = None
        self.hold_since: float | None = None
        self.descend_settled_since: float | None = None
        self.descent_threshold_reached = False
        self.touchdown_confirmed = False
        self.task_started: float | None = None
        self.phase_started: float | None = None
        self.abort_reason: str | None = None
        self.events: list[dict] = []

    def _log(self, now: float, event: str, detail: str | None = None):
        self.events.append({"t": round(now, 3), "phase": self.phase, "event": event, "detail": detail})

    def _enter_phase(self, now: float, phase: str, event: str, detail: str | None = None):
        self.phase = phase
        self.phase_started = now
        if self.task_started is None:
            self.task_started = now
        self._log(now, event, detail)

    def update_origin_soak(self, now: float, z: float, vz: float) -> bool:
        if abs(vz) <= self.cfg["settle_speed_m_s"]:
            if self.soak_since is None or abs(z - self.soak_z) > 0.05:
                self.soak_since, self.soak_z = now, z
            elif now - self.soak_since >= self.cfg["settle_s"]:
                self.z_origin = z
                self.z_ref = z
                self._enter_phase(now, "takeoff", "origin_captured", f"z_origin={z:.3f}")
                return True
        else:
            self.soak_since, self.soak_z = None, None
        return False

    def step_flight(
        self,
        *,
        now: float,
        dt_s: float,
        z: float,
        vz: float,
        mode: str | None,
        armed: bool,
        telemetry_fresh: bool,
        estimator_ok: bool,
        stop_requested: bool,
        landed_state: int | None = None,
        extended_state_age_s: float | None = None,
    ) -> str:
        if self.phase in ("aborted", "complete"):
            return self.phase
        if stop_requested:
            return self.abort(now, "operator interrupt signal")
        if not telemetry_fresh:
            return self.abort(now, "telemetry stale or missing")
        if dt_s <= 0 or not math.isfinite(dt_s) or dt_s > self.cfg["max_control_dt_s"]:
            return self.abort(now, f"control loop timer stall dt_s={dt_s:.3f}s")
        if estimator_ok is False:
            return self.abort(now, "vertical or attitude estimator invalid")
        if not armed or not is_offboard_mode(mode):
            return self.abort(now, f"pilot or FCU mode change ({mode}, armed={armed})")
        if self.task_started is not None and now - self.task_started > self.cfg["task_timeout_s"]:
            return self.abort(now, f"task timeout exceeded during {self.phase}")
        if self.phase_started is not None and now - self.phase_started > self.cfg["phase_timeout_s"]:
            if self.phase == "descend" and self.descent_threshold_reached and not self.touchdown_confirmed:
                return self.abort(now, "landing_unconfirmed_timeout")
            return self.abort(now, f"phase timeout exceeded during {self.phase}")

        z_rel = z - self.z_origin
        if z_rel > self.cfg["altitude_limit_m"] or z_rel < -0.3:
            return self.abort(now, f"altitude ceiling/floor breach z_rel={z_rel:.3f}")
        if abs(vz) > self.cfg["max_vertical_speed_m_s"]:
            return self.abort(now, f"vertical speed limit breach vz={vz:.3f}")

        target_abs = self.z_origin + self.cfg["altitude_target_m"]
        if self.phase == "takeoff":
            step = self.cfg["takeoff_speed_m_s"] * dt_s
            self.z_ref = min(target_abs, self.z_ref + step)
            if abs(z - target_abs) <= self.cfg["altitude_tolerance_m"] and abs(vz) <= self.cfg["settle_speed_m_s"]:
                self.hold_since = now
                self._enter_phase(now, "hover", "hover_started", f"z_rel={z_rel:.3f}")
        elif self.phase == "hover":
            self.z_ref = target_abs
            if abs(z - target_abs) > self.cfg["altitude_tolerance_m"]:
                self.hold_since = now
            elif now - self.hold_since >= self.cfg["hover_seconds"]:
                self.descend_settled_since = None
                self.descent_threshold_reached = False
                self.touchdown_confirmed = False
                self._enter_phase(now, "descend", "descent_started", f"z_rel={z_rel:.3f}")
        elif self.phase == "descend":
            step = self.cfg["descent_speed_m_s"] * dt_s
            self.z_ref = max(self.z_origin, self.z_ref - step)
            if z_rel <= self.cfg["landing_threshold_m"] and abs(vz) <= self.cfg["settle_speed_m_s"]:
                if self.descend_settled_since is None:
                    self.descend_settled_since = now
                elif now - self.descend_settled_since >= self.cfg["settle_s"] and not self.descent_threshold_reached:
                    self.descent_threshold_reached = True
                    self._log(now, "descent_threshold_reached", f"z_rel={z_rel:.3f}")
            else:
                self.descend_settled_since = None

            ext_fresh = (
                extended_state_age_s is not None
                and math.isfinite(extended_state_age_s)
                and 0.0 <= extended_state_age_s <= self.cfg["extended_state_timeout_s"]
            )
            if self.descent_threshold_reached and ext_fresh and landed_state == LANDED_STATE_ON_GROUND:
                self.touchdown_confirmed = True
                self._enter_phase(now, "complete", "touchdown_confirmed", f"z_rel={z_rel:.3f}, landed_state=1")
        return self.phase

    def abort(self, now: float, reason: str) -> str:
        self.phase = "aborted"
        self.abort_reason = reason
        self._log(now, "abort", reason)
        return self.phase
