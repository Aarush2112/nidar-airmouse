#!/usr/bin/env python3
"""Telemetry-only logger for supervised physical hover-thrust and battery-sag characterization.

Safety:
- Read-only MAVROS subscriptions only; zero setpoint publishers, zero arming/mode clients.
- Verifies physical COMMAND_TRANSMISSION_ENABLED is False.
- Never modifies PX4 parameters or controller calibration files.
"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from physical_altitude_control import (  # noqa: E402
    COMMAND_TRANSMISSION_ENABLED,
    LANDED_STATE_IN_AIR,
    vertical_estimator_invalid,
)

FRESHNESS_LIMITS_S = {
    "state": 2.0,
    "battery": 4.0,
    "rc": 0.50,
    "pose": 0.25,
    "vel": 0.25,
    "ext": 1.5,
    "estimator": 2.0,
}


def _quat_to_euler_deg(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (w * y - z * x)
    pitch = math.degrees(math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return round(roll, 2), round(pitch, 2), round(yaw, 2)


def _is_stable_hover_sample(s: dict) -> bool:
    """Return True only for valid, stable airborne (IN_AIR) samples."""
    if not s.get("armed") or s.get("landed_state") != LANDED_STATE_IN_AIR:
        return False
    if s.get("ch3_norm") is None or s.get("vz_m_s") is None or abs(s["vz_m_s"]) > 0.15:
        return False
    if s.get("estimator_healthy") is False or s.get("telemetry_fresh") is False:
        return False
    roll_deg = s.get("roll_deg")
    pitch_deg = s.get("pitch_deg")
    if roll_deg is not None and abs(roll_deg) > 10.0:
        return False
    if pitch_deg is not None and abs(pitch_deg) > 10.0:
        return False
    return True


def summarize_hover_samples(samples: list[dict]) -> dict:
    """Compute voltage, current, RC throttle vs PX4 thrust, and stable airborne hover statistics."""
    voltages = [s["battery_voltage_v"] for s in samples if s.get("battery_voltage_v") is not None]
    currents = [s["battery_current_a"] for s in samples if s.get("battery_current_a") is not None]

    airborne = [s for s in samples if s.get("armed") and s.get("landed_state") == LANDED_STATE_IN_AIR]
    hover = [s for s in airborne if _is_stable_hover_sample(s)]

    hover_rc_throttles = [s["ch3_norm"] for s in hover]
    hover_px4_thrusts = [s["px4_target_thrust"] for s in hover if s.get("px4_target_thrust") is not None]
    hover_vfr_throttles = [s["vfr_hud_throttle"] for s in hover if s.get("vfr_hud_throttle") is not None]
    hover_voltages = [s["battery_voltage_v"] for s in hover if s.get("battery_voltage_v") is not None]
    hover_currents = [s["battery_current_a"] for s in hover if s.get("battery_current_a") is not None]

    min_v = round(min(voltages), 3) if voltages else None
    max_v = round(max(voltages), 3) if voltages else None
    mean_rc = round(sum(hover_rc_throttles) / len(hover_rc_throttles), 4) if hover_rc_throttles else None
    return {
        "sample_count": len(samples),
        "airborne_sample_count": len(airborne),
        "hover_sample_count": len(hover),
        "sufficient_evidence_for_hover_estimate": len(hover) >= 40,
        "expected_battery_cells": 6,
        "min_battery_voltage_v": min_v,
        "max_battery_voltage_v": max_v,
        "battery_voltage_in_6s_range": (min_v is not None and 21.6 <= min_v <= max_v <= 25.5),
        "max_battery_current_a": round(max(currents), 3) if currents else None,
        "estimated_hover_throttle_norm": mean_rc,
        "estimated_hover_rc_throttle_norm": mean_rc,
        "estimated_hover_px4_thrust": (
            round(sum(hover_px4_thrusts) / len(hover_px4_thrusts), 4) if hover_px4_thrusts else None
        ),
        "estimated_hover_vfr_throttle": (
            round(sum(hover_vfr_throttles) / len(hover_vfr_throttles), 4) if hover_vfr_throttles else None
        ),
        "hover_loaded_min_voltage_v": round(min(hover_voltages), 3) if hover_voltages else None,
        "hover_loaded_mean_voltage_v": (
            round(sum(hover_voltages) / len(hover_voltages), 3) if hover_voltages else None
        ),
        "hover_loaded_max_current_a": round(max(hover_currents), 3) if hover_currents else None,
        "hover_loaded_mean_current_a": (
            round(sum(hover_currents) / len(hover_currents), 3) if hover_currents else None
        ),
        "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
    }


def run_logger(duration_s: float, log_dir: str) -> int:
    if COMMAND_TRANSMISSION_ENABLED:
        raise RuntimeError("Safety lock unexpectedly enabled")

    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import AttitudeTarget, EstimatorStatus, ExtendedState, RCIn, State, VfrHud
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState

    rclpy.init()
    node = Node("nidar_hover_characterization_logger")
    latest = {}
    samples = []

    state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(State, "/mavros/state", lambda m: latest.__setitem__("state", (m, time.monotonic())), state_qos)
    node.create_subscription(BatteryState, "/mavros/battery", lambda m: latest.__setitem__("battery", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(RCIn, "/mavros/rc/in", lambda m: latest.__setitem__("rc", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: latest.__setitem__("pose", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", lambda m: latest.__setitem__("vel", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(ExtendedState, "/mavros/extended_state", lambda m: latest.__setitem__("ext", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(EstimatorStatus, "/mavros/estimator_status", lambda m: latest.__setitem__("estimator", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(VfrHud, "/mavros/vfr_hud", lambda m: latest.__setitem__("vfr_hud", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(AttitudeTarget, "/mavros/setpoint_raw/target_attitude", lambda m: latest.__setitem__("target_attitude", (m, time.monotonic())), qos_profile_sensor_data)

    try:
        t0 = time.monotonic()
        next_sample = t0
        while rclpy.ok() and time.monotonic() - t0 < duration_s:
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            if now < next_sample:
                continue
            next_sample += 0.05  # 20 Hz
            st = latest["state"][0] if "state" in latest else None
            bat = latest["battery"][0] if "battery" in latest else None
            rc = latest["rc"][0] if "rc" in latest else None
            pose = latest["pose"][0] if "pose" in latest else None
            vel = latest["vel"][0] if "vel" in latest else None
            ext = latest["ext"][0] if "ext" in latest else None
            est = latest["estimator"][0] if "estimator" in latest else None
            vfr = latest["vfr_hud"][0] if "vfr_hud" in latest else None
            tgt = latest["target_attitude"][0] if "target_attitude" in latest else None

            ages_s = {
                k: round(now - latest[k][1], 3) if k in latest else None
                for k in (*FRESHNESS_LIMITS_S.keys(), "vfr_hud", "target_attitude")
            }
            telemetry_fresh = all(
                ages_s[k] is not None and 0.0 <= ages_s[k] <= lim
                for k, lim in FRESHNESS_LIMITS_S.items()
            )
            est_flags = None
            if est is not None:
                est_flags = {
                    "attitude_status_flag": bool(est.attitude_status_flag),
                    "pos_vert_abs_status_flag": bool(est.pos_vert_abs_status_flag),
                    "velocity_vert_status_flag": bool(est.velocity_vert_status_flag),
                }
            estimator_healthy = (not vertical_estimator_invalid(est_flags)) if est_flags is not None else False

            ch3_pwm = rc.channels[2] if (rc is not None and len(rc.channels) >= 3) else None
            ch3_norm = ((ch3_pwm - 1000.0) / 1000.0) if ch3_pwm is not None else None
            roll_deg = pitch_deg = yaw_deg = None
            if pose is not None:
                q = pose.pose.orientation
                roll_deg, pitch_deg, yaw_deg = _quat_to_euler_deg(q.w, q.x, q.y, q.z)

            samples.append({
                "t": round(now - t0, 3),
                "connected": bool(st.connected) if st else False,
                "armed": bool(st.armed) if st else False,
                "mode": st.mode if st else None,
                "battery_voltage_v": round(float(bat.voltage), 3) if bat else None,
                "battery_current_a": round(float(bat.current), 3) if bat else None,
                "ch3_pwm": ch3_pwm,
                "ch3_norm": round(ch3_norm, 4) if ch3_norm is not None else None,
                "vfr_hud_throttle": round(float(vfr.throttle), 4) if vfr else None,
                "px4_target_thrust": round(float(tgt.thrust), 4) if tgt else None,
                "z_m": round(float(pose.pose.position.z), 4) if pose else None,
                "vz_m_s": round(float(vel.twist.linear.z), 4) if vel else None,
                "roll_deg": roll_deg,
                "pitch_deg": pitch_deg,
                "yaw_deg": yaw_deg,
                "landed_state": int(ext.landed_state) if ext else None,
                "estimator_healthy": estimator_healthy,
                "telemetry_fresh": telemetry_fresh,
                "ages_s": ages_s,
            })

        summary = summarize_hover_samples(samples)
        out = Path(log_dir)
        out.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        log_path = out / f"hover_char_{ts}.json"
        log_path.write_text(json.dumps({"timestamp_utc": datetime.now(timezone.utc).isoformat(), "summary": summary, "samples": samples}, indent=2))
        print(f"HOVER_CHAR_LOG_DONE samples={summary['sample_count']} min_v={summary['min_battery_voltage_v']}V hover_samples={summary['hover_sample_count']} | Log: {log_path}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--duration", type=float, default=6.0)
    parser.add_argument("--log-dir", default=str(ROOT / "logs"))
    args = parser.parse_args()
    return run_logger(args.duration, args.log_dir)


if __name__ == "__main__":
    raise SystemExit(main())
