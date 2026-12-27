#!/usr/bin/env python3
"""ROS 2 Jazzy node and simulation CLI for Autonomous Flight V1 (barometer-only).

Safety: COMMAND_TRANSMISSION_ENABLED is hardcoded False. Zero MAVROS setpoint
publishers, arming clients, or mode-change clients are created.
"""

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from autonomous_flight_v1 import (  # noqa: E402
    AutonomousFlightV1Supervisor,
    V1StepInput,
    load_baro_v1_config,
    run_v1_simulation,
)
from physical_altitude_control import COMMAND_TRANSMISSION_ENABLED  # noqa: E402
from physical_altitude_hold_controller import decode_mavlink_identity, identity_from_vehicle_info  # noqa: E402

STOP_REQUESTED = False


def run_physical_telemetry_only(cfg_path: str, log_dir: str, duration_s: float) -> int:
    if COMMAND_TRANSMISSION_ENABLED:
        raise RuntimeError("Safety lock unexpectedly enabled")
    cfg = load_baro_v1_config(cfg_path)

    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import EstimatorStatus, ExtendedState, Mavlink, RCIn, State
    from mavros_msgs.srv import VehicleInfoGet
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import String

    class AutonomousV1Node(Node):
        def __init__(self):
            super().__init__("nidar_autonomous_flight_v1")
            self.samples = {}
            self.identity = None
            self.supervisor = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=False)
            self.last_step = None

            state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(State, "/mavros/state", lambda m: self._rx("state", m), state_qos)
            self.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: self._rx("pose", m), qos_profile_sensor_data)
            self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", lambda m: self._rx("velocity", m), qos_profile_sensor_data)
            self.create_subscription(EstimatorStatus, "/mavros/estimator_status", lambda m: self._rx("estimator", m), qos_profile_sensor_data)
            self.create_subscription(BatteryState, "/mavros/battery", lambda m: self._rx("battery", m), qos_profile_sensor_data)
            self.create_subscription(ExtendedState, "/mavros/extended_state", lambda m: self._rx("extended_state", m), qos_profile_sensor_data)
            self.create_subscription(RCIn, "/mavros/rc/in", lambda m: self._rx("rc", m), qos_profile_sensor_data)
            self.create_subscription(Mavlink, "/mavros/mavlink/from", self._on_mavlink, qos_profile_sensor_data)
            self.cli = self.create_client(VehicleInfoGet, "/mavros/vehicle_info_get")
            self._fut = None

            # Optional read-only GCS status topic (never a dependency for mission execution).
            self.gcs_pub = self.create_publisher(String, "/nidar/v1_mission_status", 10)
            self.create_timer(1.0 / float(cfg["control_rate_hz"]), self._on_timer)

        def _rx(self, key, msg):
            self.samples[key] = (msg, time.monotonic())

        def _on_mavlink(self, msg):
            self.identity = decode_mavlink_identity(msg.msgid, list(msg.payload64), msg.sysid, msg.compid, self.identity)

        def _poll_vehicle_info(self):
            if self._fut is None and self.cli.service_is_ready():
                self._fut = self.cli.call_async(VehicleInfoGet.Request())
            elif self._fut is not None and self._fut.done():
                res = self._fut.result()
                if res and res.vehicles:
                    self.identity = identity_from_vehicle_info(res.vehicles[0])

        def _on_timer(self):
            self._poll_vehicle_info()
            now = time.monotonic()
            dt = (1.0 / float(cfg["control_rate_hz"])) if self.last_step is None else (now - self.last_step)
            self.last_step = now

            ages = {
                k: (now - self.samples[k][1] if k in self.samples else None)
                for k in ("state", "pose", "velocity", "estimator", "battery", "extended_state", "rc")
            }
            st = self.samples["state"][0] if "state" in self.samples else None
            pose = self.samples["pose"][0] if "pose" in self.samples else None
            vel = self.samples["velocity"][0] if "velocity" in self.samples else None
            est = self.samples["estimator"][0] if "estimator" in self.samples else None
            bat = self.samples["battery"][0] if "battery" in self.samples else None
            ext = self.samples["extended_state"][0] if "extended_state" in self.samples else None
            rc = self.samples["rc"][0] if "rc" in self.samples else None

            ch5_idx = int(cfg["rc_auto_channel"]) - 1
            ch5_pwm = rc.channels[ch5_idx] if (rc is not None and len(rc.channels) > ch5_idx) else None

            flags = None
            if est is not None:
                flags = {
                    "attitude_status_flag": est.attitude_status_flag,
                    "pos_vert_abs_status_flag": est.pos_vert_abs_status_flag,
                    "velocity_vert_status_flag": est.velocity_vert_status_flag,
                }

            rec = self.supervisor.step(V1StepInput(
                now_s=now,
                dt_s=dt,
                fcu_connected=bool(st.connected) if st is not None else False,
                armed=bool(st.armed) if st is not None else False,
                px4_mode=st.mode if st is not None else None,
                identity=self.identity,
                sample_ages=ages,
                estimator_flags=flags,
                z_m=pose.pose.position.z if pose is not None else None,
                vz_m_s=vel.twist.linear.z if vel is not None else None,
                battery_voltage_v=bat.voltage if bat is not None else None,
                ch5_pwm=ch5_pwm,
                landed_state=ext.landed_state if ext is not None else None,
                stop_requested=STOP_REQUESTED,
                setpoint_stream_ready=False,
            ))
            self.gcs_pub.publish(String(data=json.dumps(asdict(rec))))

    rclpy.init()
    node = AutonomousV1Node()

    def _handle_sig(_sig, _frame):
        global STOP_REQUESTED
        STOP_REQUESTED = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    try:
        deadline = time.monotonic() + duration_s
        while rclpy.ok() and not STOP_REQUESTED and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        out_dir = Path(log_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        log_path = out_dir / f"v1_telemetry_only_{ts}.json"
        payload = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
            "final_state": node.supervisor.state.value,
            "events": node.supervisor.events,
            "published_count": node.supervisor.publisher.published_count,
            "suppressed_count": node.supervisor.publisher.suppressed_count,
            "record_count": len(node.supervisor.records),
            "last_record": asdict(node.supervisor.records[-1]) if node.supervisor.records else None,
        }
        log_path.write_text(json.dumps(payload, indent=2))
        print(f"V1_TELEMETRY_DONE state={payload['final_state']} published={payload['published_count']} | Log: {log_path}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--mode", choices=("simulation", "telemetry-only"), default="simulation")
    parser.add_argument("--config", default=str(ROOT / "config/baro_altitude_hold_10s.json"))
    parser.add_argument("--log-dir", default=str(ROOT / "logs"))
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()

    if args.mode == "simulation":
        res = run_v1_simulation(args.config)
        out_dir = Path(args.log_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        sim_log = out_dir / f"v1_simulation_{ts}.json"
        sim_log.write_text(json.dumps(res, indent=2))
        print(
            f"V1_SIM_DONE state={res['final_state']} hover={res['hover_timer_s']}s "
            f"max_z={res['max_rel_altitude_m']}m published={res['published_count']} | Log: {sim_log}"
        )
        return 0 if res["final_state"] == "COMPLETE" and res["mission_completed"] else 1
    return run_physical_telemetry_only(args.config, args.log_dir, args.duration)


if __name__ == "__main__":
    raise SystemExit(main())
