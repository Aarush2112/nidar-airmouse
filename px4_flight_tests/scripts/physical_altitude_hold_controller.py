#!/usr/bin/env python3
"""Standalone physical YARI altitude-only controller (command transmission LOCKED).

This node is strictly separate from SIH simulation scripts and never transmits
SET_ATTITUDE_TARGET, arming, or mode-change commands while
COMMAND_TRANSMISSION_ENABLED is False.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import signal
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.physical_altitude_control import (
    ATTITUDE_THRUST_TYPE_MASK,
    COMMAND_TRANSMISSION_ENABLED,
    AttitudeThrustSetpoint,
    FcuIdentity,
    LockedSetpointPublisher,
    PhysicalAltitudeStateMachine,
    VerticalThrustController,
    check_physical_readiness,
    level_quaternion_from_yaw,
    load_physical_config,
    vertical_estimator_invalid,
)

STOP_REQUESTED = False


def handle_signal(_signum, _frame):
    global STOP_REQUESTED
    STOP_REQUESTED = True


signal.signal(signal.SIGINT, handle_signal)
signal.signal(signal.SIGTERM, handle_signal)


def decode_mavlink_identity(msg_id: int, payload64: list[int], sysid: int, compid: int, current: FcuIdentity | None) -> FcuIdentity | None:
    """Extract heartbeat identity (autopilot/type) and firmware-version identity (AUTOPILOT_VERSION)."""
    raw = b"".join(struct.pack("<Q", word) for word in payload64)
    if msg_id == 0 and len(raw) >= 9:  # HEARTBEAT
        veh_type = raw[4]
        autopilot = raw[5]
        if autopilot == 8:  # MAV_AUTOPILOT_INVALID
            return current
        return FcuIdentity(
            firmware_version=current.firmware_version if current else None,
            autopilot=autopilot,
            vehicle_type=veh_type,
            sysid=sysid,
            compid=compid,
        )
    if msg_id == 148 and len(raw) >= 12:  # AUTOPILOT_VERSION
        sw = struct.unpack_from("<I", raw, 8)[0]
        fw = f"{(sw >> 24) & 0xFF}.{(sw >> 16) & 0xFF}.{(sw >> 8) & 0xFF}"
        return FcuIdentity(
            firmware_version=fw,
            autopilot=current.autopilot if current else None,
            vehicle_type=current.vehicle_type if current else None,
            sysid=sysid,
            compid=compid,
        )
    return current


def identity_from_vehicle_info(info) -> FcuIdentity | None:
    """Extract FcuIdentity from mavros_msgs/VehicleInfo (/mavros/vehicle_info/get)."""
    HAVE_INFO_HEARTBEAT = 1
    HAVE_INFO_AUTOPILOT_VERSION = 2
    if info is None or not (info.available_info & HAVE_INFO_HEARTBEAT):
        return None
    fw = None
    if info.available_info & HAVE_INFO_AUTOPILOT_VERSION:
        sw = info.flight_sw_version
        fw = f"{(sw >> 24) & 0xFF}.{(sw >> 16) & 0xFF}.{(sw >> 8) & 0xFF}"
    return FcuIdentity(
        firmware_version=fw,
        autopilot=info.autopilot,
        vehicle_type=info.type,
        sysid=info.sysid,
        compid=info.compid,
    )


def build_attitude_target_msg(setpoint: AttitudeThrustSetpoint, stamp_msg=None):
    """Construct a mavros_msgs/AttitudeTarget message from a validated setpoint."""
    from mavros_msgs.msg import AttitudeTarget

    msg = AttitudeTarget()
    if stamp_msg is not None:
        msg.header.stamp = stamp_msg
    msg.header.frame_id = "base_link"
    msg.type_mask = setpoint.type_mask
    w, x, y, z = setpoint.q_wxyz
    msg.orientation.w = w
    msg.orientation.x = x
    msg.orientation.y = y
    msg.orientation.z = z
    msg.body_rate.x = 0.0
    msg.body_rate.y = 0.0
    msg.body_rate.z = 0.0
    msg.thrust = float(setpoint.thrust)
    return msg


@dataclass
class TelemetrySnapshot:
    now: float
    fcu_connected: bool
    armed: bool
    mode: str | None
    identity: FcuIdentity | None
    sample_ages: dict[str, float | None]
    estimator_flags: dict | None
    z: float | None
    vz: float | None
    yaw_rad: float
    battery_voltage_v: float | None
    landed_state: int | None = None
    extended_state_age_s: float | None = None


class PhysicalControlLoop:
    """30 Hz deterministic control/supervision loop with timer-stall abort and hard-locked publisher."""

    def __init__(self, cfg: dict, *, publisher: LockedSetpointPublisher | None = None):
        self.cfg = cfg
        self.timeouts = {
            "state": cfg["state_timeout_s"],
            "pose": cfg["telemetry_timeout_s"],
            "velocity": cfg["telemetry_timeout_s"],
            "estimator": cfg["estimator_timeout_s"],
            "battery": cfg["battery_timeout_s"],
        }
        self.ctrl = VerticalThrustController(cfg)
        self.sm = PhysicalAltitudeStateMachine(cfg)
        self.publisher = publisher or LockedSetpointPublisher()
        self.last_step_at: float | None = None
        self.readiness_reasons: list[str] = []

    def _telemetry_fresh(self, snap: TelemetrySnapshot) -> bool:
        for k, limit in self.timeouts.items():
            age = snap.sample_ages.get(k)
            if age is None or not math.isfinite(age) or age < 0 or age > limit:
                return False
        return True

    def step_once(self, snap: TelemetrySnapshot, *, stop_requested: bool = False) -> str:
        dt_s = 1.0 / self.cfg["control_rate_hz"] if self.last_step_at is None else snap.now - self.last_step_at
        self.last_step_at = snap.now

        if self.sm.phase == "preflight":
            self.readiness_reasons = check_physical_readiness(
                fcu_connected=snap.fcu_connected,
                armed=snap.armed,
                mode=snap.mode,
                identity=snap.identity,
                expected_firmware=self.cfg["expected_firmware_version"],
                expected_autopilot=self.cfg["expected_autopilot"],
                expected_vehicle_type=self.cfg["expected_vehicle_type"],
                sample_ages=snap.sample_ages,
                timeouts=self.timeouts,
                estimator_flags=snap.estimator_flags,
                z_value=snap.z,
                vz_value=snap.vz,
                battery_voltage_v=snap.battery_voltage_v,
                min_battery_voltage_v=self.cfg["min_battery_voltage_v"],
                require_disarmed=True,
            )
            if not self.readiness_reasons and snap.z is not None and snap.vz is not None:
                self.sm.update_origin_soak(snap.now, snap.z, snap.vz)
            return self.sm.phase

        fresh = self._telemetry_fresh(snap)
        est_ok = not vertical_estimator_invalid(snap.estimator_flags)
        if snap.z is None or snap.vz is None or not math.isfinite(snap.z) or not math.isfinite(snap.vz):
            self.sm.abort(snap.now, "non-finite vertical telemetry")
            self.ctrl.reset()
            return self.sm.phase

        phase = self.sm.step_flight(
            now=snap.now,
            dt_s=dt_s,
            z=snap.z,
            vz=snap.vz,
            mode=snap.mode,
            armed=snap.armed,
            telemetry_fresh=fresh,
            estimator_ok=est_ok,
            stop_requested=stop_requested,
            landed_state=snap.landed_state,
            extended_state_age_s=snap.extended_state_age_s,
        )
        if phase in ("takeoff", "hover", "descend") and self.sm.z_ref is not None:
            out = self.ctrl.compute(
                z_target_m=self.sm.z_ref,
                z_current_m=snap.z,
                vz_current_m_s=snap.vz,
                dt_s=dt_s,
                telemetry_fresh=fresh,
            )
            sp = None
            if out.should_publish and out.thrust is not None:
                sp = AttitudeThrustSetpoint(q_wxyz=level_quaternion_from_yaw(snap.yaw_rad), thrust=out.thrust)
            self.publisher.publish(sp, out)
        else:
            self.ctrl.reset()
        return phase


def run_controller(cfg_path: str, log_dir: str, *, duration_s: float = 10.0) -> int:
    if COMMAND_TRANSMISSION_ENABLED:
        raise RuntimeError("Safety lock unexpectedly enabled")
    cfg = load_physical_config(cfg_path)

    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import EstimatorStatus, ExtendedState, Mavlink, State
    from mavros_msgs.srv import VehicleInfoGet
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState

    class PhysicalAltitudeHoldNode(Node):
        def __init__(self):
            super().__init__("nidar_physical_altitude_hold")
            self.samples = {}
            self.identity: FcuIdentity | None = None
            self.loop = PhysicalControlLoop(cfg)
            self._veh_info_future = None
            state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(State, "/mavros/state", lambda m: self._rx("state", m), state_qos)
            self.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: self._rx("pose", m), qos_profile_sensor_data)
            self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", lambda m: self._rx("velocity", m), qos_profile_sensor_data)
            self.create_subscription(EstimatorStatus, "/mavros/estimator_status", lambda m: self._rx("estimator", m), qos_profile_sensor_data)
            self.create_subscription(BatteryState, "/mavros/battery", lambda m: self._rx("battery", m), qos_profile_sensor_data)
            self.create_subscription(ExtendedState, "/mavros/extended_state", lambda m: self._rx("extended_state", m), qos_profile_sensor_data)
            self.create_subscription(Mavlink, "/mavros/mavlink/from", self._on_mavlink, qos_profile_sensor_data)
            self.veh_info_client = self.create_client(VehicleInfoGet, "/mavros/vehicle_info/get")
            # Note: No /mavros/setpoint_raw/attitude publisher is created while COMMAND_TRANSMISSION_ENABLED is False.
            self.timer = self.create_timer(1.0 / cfg["control_rate_hz"], self._on_timer)

        def _rx(self, key, msg):
            self.samples[key] = (msg, time.monotonic())

        def _on_mavlink(self, msg):
            self.identity = decode_mavlink_identity(msg.msgid, list(msg.payload64), msg.sysid, msg.compid, self.identity)

        def _poll_vehicle_info(self):
            if self.identity is not None and self.identity.firmware_version is not None:
                return
            if self._veh_info_future is not None and self._veh_info_future.done():
                try:
                    resp = self._veh_info_future.result()
                    if resp.success and resp.vehicles:
                        self.identity = identity_from_vehicle_info(resp.vehicles[0])
                except Exception:
                    pass
                self._veh_info_future = None
            elif self._veh_info_future is None and self.veh_info_client.service_is_ready():
                self._veh_info_future = self.veh_info_client.call_async(VehicleInfoGet.Request(get_all=False))

        def _on_timer(self):
            self._poll_vehicle_info()
            now = time.monotonic()
            ages = {k: (None if k not in self.samples else now - self.samples[k][1]) for k in ("state", "pose", "velocity", "estimator", "battery")}
            ext_age = None if "extended_state" not in self.samples else now - self.samples["extended_state"][1]
            st = self.samples.get("state", (None,))[0]
            pose = self.samples.get("pose", (None,))[0]
            vel = self.samples.get("velocity", (None,))[0]
            est = self.samples.get("estimator", (None,))[0]
            bat = self.samples.get("battery", (None,))[0]
            ext = self.samples.get("extended_state", (None,))[0]
            est_flags = None if est is None else {
                "attitude_status_flag": est.attitude_status_flag,
                "pos_vert_abs_status_flag": est.pos_vert_abs_status_flag,
                "velocity_vert_status_flag": est.velocity_vert_status_flag,
            }
            snap = TelemetrySnapshot(
                now=now,
                fcu_connected=bool(st and st.connected),
                armed=bool(st and st.armed),
                mode=None if st is None else st.mode,
                identity=self.identity,
                sample_ages=ages,
                estimator_flags=est_flags,
                z=None if pose is None else pose.pose.position.z,
                vz=None if vel is None else vel.twist.linear.z,
                yaw_rad=0.0,
                battery_voltage_v=None if bat is None else bat.voltage,
                landed_state=None if ext is None else int(ext.landed_state),
                extended_state_age_s=ext_age,
            )
            self.loop.step_once(snap, stop_requested=STOP_REQUESTED)

    rclpy.init()
    node = PhysicalAltitudeHoldNode()
    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    out_dir = Path(log_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    json_log = out_dir / f"physical_alt_ctrl_{ts}.json"
    txt_log = out_dir / f"physical_alt_ctrl_{ts}.txt"

    try:
        deadline = time.monotonic() + duration_s
        while rclpy.ok() and not STOP_REQUESTED and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        summary = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
            "type_mask": ATTITUDE_THRUST_TYPE_MASK,
            "phase": node.loop.sm.phase,
            "readiness_reasons": node.loop.readiness_reasons,
            "events": node.loop.sm.events,
            "published_count": node.loop.publisher.published_count,
            "suppressed_count": node.loop.publisher.suppressed_count,
            "status": "LOCKED_NO_TRANSMISSION",
        }
        json_log.write_text(json.dumps(summary, indent=2))
        txt_log.write_text(f"Status: {summary['status']}\nPhase: {summary['phase']}\nReasons: {summary['readiness_reasons']}\n")
        return 0 if not node.loop.readiness_reasons else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--config", default=str(ROOT / "config/physical_altitude_hold_60s.json"))
    parser.add_argument("--log-dir", default=str(ROOT / "logs"))
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()
    return run_controller(args.config, args.log_dir, duration_s=args.duration)


if __name__ == "__main__":
    raise SystemExit(main())
