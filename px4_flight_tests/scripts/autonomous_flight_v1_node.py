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
    MissionV1State,
    V1StepInput,
    load_baro_v1_config,
    run_v1_simulation,
)
from physical_altitude_control import (  # noqa: E402
    COMMAND_TRANSMISSION_ENABLED,
    LANDED_STATE_IN_AIR,
    LANDED_STATE_ON_GROUND,
)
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


def _run_dry_run_checks(cfg: dict, phys: dict) -> dict:
    """Execute simulated actuator mission, cancellation, and restart-prevention using live physical FCU baseline."""
    if COMMAND_TRANSMISSION_ENABLED:
        raise RuntimeError("Safety lock unexpectedly enabled")

    dt = 1.0 / float(cfg["control_rate_hz"])
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    z_sim = float(phys["z_baro_m"])
    vz_sim = 0.0
    hover_ref = float(cfg["hover_thrust_reference"])
    g = 9.81
    t = 0.0
    max_z_rel = 0.0
    land_timer = 0.0
    states_visited = []

    def step_sup(armed: bool, mode: str, ch5_pwm: int, landed_state: int, z_val: float, vz_val: float):
        rec = sup.step(V1StepInput(
            now_s=t, dt_s=dt, fcu_connected=True, armed=armed, px4_mode=mode,
            identity=phys["identity"], sample_ages=phys["sample_ages"],
            estimator_flags=phys["estimator_flags"], z_m=z_val, vz_m_s=vz_val,
            battery_voltage_v=phys["battery_voltage_v"], ch5_pwm=ch5_pwm,
            landed_state=landed_state, setpoint_stream_ready=True,
        ))
        if not states_visited or states_visited[-1] != rec.mission_state:
            states_visited.append(rec.mission_state)
        return rec

    # 1. Reach READY with live physical baseline in MANUAL
    for _ in range(30):
        t += dt
        rec = step_sup(True, "MANUAL", 1000, LANDED_STATE_ON_GROUND, z_sim, 0.0)
        if sup.state == MissionV1State.READY:
            break

    # 2. Trigger CH5 AUTO and run 1D simulated plant through TAKEOFF -> STABILIZE -> HOVER (10s) -> LAND -> COMPLETE
    for _ in range(int(40.0 / dt)):
        t += dt
        if sup.state in (MissionV1State.READY, MissionV1State.AUTO_REQUESTED):
            mode, landed, armed = "OFFBOARD", LANDED_STATE_ON_GROUND, True
        elif sup.state == MissionV1State.LAND:
            mode, armed = "AUTO.LAND", True
            land_timer += dt
            if land_timer > 1.0 and z_sim <= float(phys["z_baro_m"]) + 0.03:
                landed, armed = LANDED_STATE_ON_GROUND, False
            else:
                landed = LANDED_STATE_IN_AIR
        elif sup.state == MissionV1State.COMPLETE:
            break
        else:
            mode, landed, armed = "OFFBOARD", LANDED_STATE_IN_AIR, True

        rec = step_sup(armed, mode, 1500, landed, z_sim, vz_sim)
        if sup.state in (MissionV1State.TAKEOFF, MissionV1State.STABILIZE, MissionV1State.HOVER):
            thrust = rec.thrust_output if rec.thrust_output is not None else hover_ref
            az = ((thrust / hover_ref) - 1.0) * g
            vz_sim = max(-0.6, min(0.6, vz_sim + az * dt))
            z_sim = max(float(phys["z_baro_m"]), z_sim + vz_sim * dt)
        elif sup.state == MissionV1State.LAND:
            vz_sim = -0.35 if z_sim > float(phys["z_baro_m"]) + 0.02 else 0.0
            z_sim = max(float(phys["z_baro_m"]), z_sim + vz_sim * dt)
        max_z_rel = max(max_z_rel, z_sim - float(phys["z_baro_m"]))

    # 3. Verify restart prevention when COMPLETE
    t += dt
    restart_rec = step_sup(False, "MANUAL", 1000, LANDED_STATE_ON_GROUND, float(phys["z_baro_m"]), 0.0)
    t += dt
    restart_rec2 = step_sup(True, "OFFBOARD", 1500, LANDED_STATE_ON_GROUND, float(phys["z_baro_m"]), 0.0)
    restart_prevented = (restart_rec2.mission_state == "COMPLETE" and restart_rec2.mission_completed is True)

    # 4. Verify CH5 MANUAL cancellation in a fresh supervisor instance
    cancel_sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    tc = 0.0
    for _ in range(30):
        tc += dt
        cancel_sup.step(V1StepInput(
            now_s=tc, dt_s=dt, fcu_connected=True, armed=True, px4_mode="MANUAL",
            identity=phys["identity"], sample_ages=phys["sample_ages"],
            estimator_flags=phys["estimator_flags"], z_m=float(phys["z_baro_m"]), vz_m_s=0.0,
            battery_voltage_v=phys["battery_voltage_v"], ch5_pwm=1000,
            landed_state=LANDED_STATE_ON_GROUND, setpoint_stream_ready=True,
        ))
        if cancel_sup.state == MissionV1State.READY:
            break
    tc += dt
    cancel_sup.step(V1StepInput(
        now_s=tc, dt_s=dt, fcu_connected=True, armed=True, px4_mode="OFFBOARD",
        identity=phys["identity"], sample_ages=phys["sample_ages"],
        estimator_flags=phys["estimator_flags"], z_m=float(phys["z_baro_m"]) + 0.3, vz_m_s=0.1,
        battery_voltage_v=phys["battery_voltage_v"], ch5_pwm=1500,
        landed_state=LANDED_STATE_IN_AIR, setpoint_stream_ready=True,
    ))
    tc += dt
    cancel_rec = cancel_sup.step(V1StepInput(
        now_s=tc, dt_s=dt, fcu_connected=True, armed=True, px4_mode="MANUAL",
        identity=phys["identity"], sample_ages=phys["sample_ages"],
        estimator_flags=phys["estimator_flags"], z_m=float(phys["z_baro_m"]) + 0.3, vz_m_s=0.0,
        battery_voltage_v=phys["battery_voltage_v"], ch5_pwm=1000,
        landed_state=LANDED_STATE_IN_AIR, setpoint_stream_ready=True,
    ))

    return {
        "final_state": sup.state.value,
        "states_visited": states_visited,
        "max_rel_altitude_m": round(max_z_rel, 4),
        "hover_timer_s": round(sup.records[-1].hover_timer_s if sup.records else 0.0, 3),
        "mission_completed": sup.mission_completed,
        "restart_prevented": restart_prevented,
        "cancellation_verified": (cancel_rec.mission_state == "ABORT" and "pilot_rc_takeover" in (cancel_rec.abort_reason or "")),
        "cancellation_reason": cancel_rec.abort_reason,
        "physical_commands_published": 0,
        "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
    }


def run_hardware_dry_run(cfg_path: str, log_dir: str, wait_for_ch5: bool = False, timeout_s: float = 15.0) -> int:
    """Connect read-only to physical YARI FCU, verify live telemetry + CH5, and run simulated dry run."""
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

    rclpy.init()
    node = Node("nidar_v1_hardware_dry_run")
    samples = {}
    identity = [None]
    state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(State, "/mavros/state", lambda m: samples.__setitem__("state", (m, time.monotonic())), state_qos)
    node.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: samples.__setitem__("pose", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", lambda m: samples.__setitem__("velocity", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(EstimatorStatus, "/mavros/estimator_status", lambda m: samples.__setitem__("estimator", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(BatteryState, "/mavros/battery", lambda m: samples.__setitem__("battery", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(ExtendedState, "/mavros/extended_state", lambda m: samples.__setitem__("extended_state", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(RCIn, "/mavros/rc/in", lambda m: samples.__setitem__("rc", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(Mavlink, "/mavros/mavlink/from", lambda m: identity.__setitem__(0, decode_mavlink_identity(m.msgid, list(m.payload64), m.sysid, m.compid, identity[0])), qos_profile_sensor_data)
    veh_cli = node.create_client(VehicleInfoGet, "/mavros/vehicle_info_get")
    veh_fut = None

    try:
        t0 = time.monotonic()
        ch5_seen_manual = False
        ch5_seen_auto = False
        ch5_pwms = []
        sup_phys = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=False)

        while rclpy.ok() and time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.05)
            if veh_fut is None and veh_cli.service_is_ready():
                veh_fut = veh_cli.call_async(VehicleInfoGet.Request())
            elif veh_fut is not None and veh_fut.done():
                res = veh_fut.result()
                if res and res.vehicles:
                    identity[0] = identity_from_vehicle_info(res.vehicles[0])

            now = time.monotonic()
            ages = {k: (now - samples[k][1] if k in samples else None) for k in ("state", "pose", "velocity", "estimator", "battery", "extended_state", "rc")}
            st = samples["state"][0] if "state" in samples else None
            pose = samples["pose"][0] if "pose" in samples else None
            vel = samples["velocity"][0] if "velocity" in samples else None
            est = samples["estimator"][0] if "estimator" in samples else None
            bat = samples["battery"][0] if "battery" in samples else None
            ext = samples["extended_state"][0] if "extended_state" in samples else None
            rc = samples["rc"][0] if "rc" in samples else None

            ch5_idx = int(cfg["rc_auto_channel"]) - 1
            ch5_pwm = rc.channels[ch5_idx] if (rc is not None and len(rc.channels) > ch5_idx) else None
            if ch5_pwm is not None:
                ch5_pwms.append(int(ch5_pwm))
                if cfg["rc_manual_pwm_min"] <= ch5_pwm <= cfg["rc_manual_pwm_max"]:
                    ch5_seen_manual = True
                if cfg["rc_auto_pwm_min"] <= ch5_pwm <= cfg["rc_auto_pwm_max"]:
                    ch5_seen_auto = True

            flags = None
            if est is not None:
                flags = {
                    "attitude_status_flag": bool(est.attitude_status_flag),
                    "pos_vert_abs_status_flag": bool(est.pos_vert_abs_status_flag),
                    "velocity_vert_status_flag": bool(est.velocity_vert_status_flag),
                }

            rec = sup_phys.step(V1StepInput(
                now_s=now, dt_s=0.05,
                fcu_connected=bool(st.connected) if st else False,
                armed=bool(st.armed) if st else False,
                px4_mode=st.mode if st else None,
                identity=identity[0], sample_ages=ages, estimator_flags=flags,
                z_m=pose.pose.position.z if pose else None,
                vz_m_s=vel.twist.linear.z if vel else None,
                battery_voltage_v=bat.voltage if bat else None,
                ch5_pwm=ch5_pwm,
                landed_state=ext.landed_state if ext else None,
                setpoint_stream_ready=False,
            ))
            if sup_phys.state == MissionV1State.READY and (not wait_for_ch5 or ch5_seen_auto):
                break

        if st is None or pose is None or vel is None or est is None or bat is None:
            print("DRY_RUN_FAIL: incomplete physical telemetry")
            return 1

        phys_baseline = {
            "fcu_connected": bool(st.connected),
            "armed": bool(st.armed),
            "mode": st.mode,
            "identity": identity[0],
            "sample_ages": {k: 0.02 for k in ("state", "pose", "velocity", "estimator", "battery", "extended_state", "rc")},
            "estimator_flags": {
                "attitude_status_flag": bool(est.attitude_status_flag),
                "pos_vert_abs_status_flag": bool(est.pos_vert_abs_status_flag),
                "velocity_vert_status_flag": bool(est.velocity_vert_status_flag),
            },
            "z_baro_m": round(float(pose.pose.position.z), 4),
            "vz_baro_m_s": round(float(vel.twist.linear.z), 4),
            "battery_voltage_v": round(float(bat.voltage), 3),
            "ch5_pwm_min": min(ch5_pwms) if ch5_pwms else None,
            "ch5_pwm_max": max(ch5_pwms) if ch5_pwms else None,
            "ch5_seen_manual": ch5_seen_manual,
            "ch5_seen_auto": ch5_seen_auto,
            "physical_supervisor_state": sup_phys.state.value,
        }
        sim_res = _run_dry_run_checks(cfg, phys_baseline)

        out_dir = Path(log_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        log_path = out_dir / f"v1_hardware_dry_run_{ts}.json"
        phys_log = dict(phys_baseline)
        phys_log["identity"] = asdict(identity[0]) if identity[0] else None
        payload = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
            "hover_thrust_calibrated": bool(cfg.get("hover_thrust_calibrated")),
            "physical_telemetry": phys_log,
            "simulated_mission": sim_res,
        }
        log_path.write_text(json.dumps(payload, indent=2))
        print(
            f"V1_HARDWARE_DRY_RUN_DONE phys_state={phys_baseline['physical_supervisor_state']} "
            f"sim_state={sim_res['final_state']} max_z={sim_res['max_rel_altitude_m']}m "
            f"hover={sim_res['hover_timer_s']}s restart_prevented={sim_res['restart_prevented']} "
            f"cancel={sim_res['cancellation_verified']} published=0 | Log: {log_path}"
        )
        ok = (
            phys_baseline["physical_supervisor_state"] in ("READY", "AUTO_REQUESTED")
            and sim_res["final_state"] == "COMPLETE"
            and sim_res["restart_prevented"]
            and sim_res["cancellation_verified"]
            and not COMMAND_TRANSMISSION_ENABLED
        )
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--mode", choices=("simulation", "telemetry-only", "hardware-dry-run"), default="simulation")
    parser.add_argument("--config", default=str(ROOT / "config/baro_altitude_hold_10s.json"))
    parser.add_argument("--log-dir", default=str(ROOT / "logs"))
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--wait-for-ch5", action="store_true")
    args = parser.parse_args()

    if args.mode == "hardware-dry-run":
        return run_hardware_dry_run(args.config, args.log_dir, wait_for_ch5=args.wait_for_ch5)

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
