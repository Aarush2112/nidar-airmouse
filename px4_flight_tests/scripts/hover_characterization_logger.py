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
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from physical_altitude_control import COMMAND_TRANSMISSION_ENABLED  # noqa: E402


def summarize_hover_samples(samples: list[dict]) -> dict:
    """Compute voltage, current, throttle, and hover-window statistics from recorded samples."""
    voltages = [s["battery_voltage_v"] for s in samples if s.get("battery_voltage_v") is not None]
    currents = [s["battery_current_a"] for s in samples if s.get("battery_current_a") is not None]
    hover_throttles = [
        s["ch3_norm"]
        for s in samples
        if s.get("armed") and s.get("landed_state") != 1 and s.get("ch3_norm") is not None
        and s.get("vz_m_s") is not None and abs(s["vz_m_s"]) <= 0.15
    ]
    min_v = round(min(voltages), 3) if voltages else None
    max_v = round(max(voltages), 3) if voltages else None
    return {
        "sample_count": len(samples),
        "expected_battery_cells": 6,
        "min_battery_voltage_v": min_v,
        "max_battery_voltage_v": max_v,
        "battery_voltage_in_6s_range": (min_v is not None and 21.6 <= min_v <= max_v <= 25.5),
        "max_battery_current_a": round(max(currents), 3) if currents else None,
        "hover_sample_count": len(hover_throttles),
        "estimated_hover_throttle_norm": round(sum(hover_throttles) / len(hover_throttles), 4) if hover_throttles else None,
        "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
    }


def run_logger(duration_s: float, log_dir: str) -> int:
    if COMMAND_TRANSMISSION_ENABLED:
        raise RuntimeError("Safety lock unexpectedly enabled")

    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import ExtendedState, RCIn, State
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
            ch3_pwm = rc.channels[2] if (rc is not None and len(rc.channels) >= 3) else None
            ch3_norm = ((ch3_pwm - 1000.0) / 1000.0) if ch3_pwm is not None else None
            samples.append({
                "t": round(now - t0, 3),
                "connected": bool(st.connected) if st else False,
                "armed": bool(st.armed) if st else False,
                "mode": st.mode if st else None,
                "battery_voltage_v": round(float(bat.voltage), 3) if bat else None,
                "battery_current_a": round(float(bat.current), 3) if bat else None,
                "ch3_pwm": ch3_pwm,
                "ch3_norm": round(ch3_norm, 4) if ch3_norm is not None else None,
                "z_m": round(float(pose.pose.position.z), 4) if pose else None,
                "vz_m_s": round(float(vel.twist.linear.z), 4) if vel else None,
                "landed_state": int(ext.landed_state) if ext else None,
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
