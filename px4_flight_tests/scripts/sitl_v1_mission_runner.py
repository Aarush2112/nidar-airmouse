#!/usr/bin/env python3
"""Strictly isolated PX4 SITL (SIH) mission & failsafe runner for Autonomous Flight V1.

Safety isolation:
- Refuses to run unless ROS_DOMAIN_ID == '76'.
- Never opens serial devices or physical FCU endpoints.
- Never modifies physical_altitude_control.COMMAND_TRANSMISSION_ENABLED (remains False).
"""

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
import os
from pathlib import Path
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
    load_sitl_baro_v1_config,
)
from physical_altitude_control import (  # noqa: E402
    ATTITUDE_THRUST_TYPE_MASK,
    COMMAND_TRANSMISSION_ENABLED,
    level_quaternion_from_yaw,
)
from physical_altitude_hold_controller import decode_mavlink_identity, identity_from_vehicle_info  # noqa: E402


def assert_sitl_isolation() -> None:
    if os.environ.get("ROS_DOMAIN_ID") != "76":
        raise RuntimeError("SITL transport requires ROS_DOMAIN_ID=76")
    if COMMAND_TRANSMISSION_ENABLED is not False:
        raise RuntimeError("Physical COMMAND_TRANSMISSION_ENABLED must remain False")


def run_sitl_scenario(scenario: str, log_dir: str, max_s: float = 55.0) -> dict:
    assert_sitl_isolation()
    cfg = load_sitl_baro_v1_config(ROOT / "config" / "sitl_baro_altitude_hold_10s.json")
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)

    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import AttitudeTarget, EstimatorStatus, ExtendedState, ManualControl, Mavlink, ParamValue, State
    from mavros_msgs.srv import CommandBool, ParamSet, SetMode, VehicleInfoGet
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState

    rclpy.init()
    node = Node(f"nidar_sitl_v1_{scenario}")
    samples = {}
    identity = [None]
    state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(State, "/mavros/state", lambda m: samples.__setitem__("state", (m, time.monotonic())), state_qos)
    node.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: samples.__setitem__("pose", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", lambda m: samples.__setitem__("velocity", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(EstimatorStatus, "/mavros/estimator_status", lambda m: samples.__setitem__("estimator", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(BatteryState, "/mavros/battery", lambda m: samples.__setitem__("battery", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(ExtendedState, "/mavros/extended_state", lambda m: samples.__setitem__("extended_state", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(Mavlink, "/mavros/mavlink/from", lambda m: identity.__setitem__(0, decode_mavlink_identity(m.msgid, list(m.payload64), m.sysid, m.compid, identity[0])), qos_profile_sensor_data)

    veh_cli = node.create_client(VehicleInfoGet, "/mavros/vehicle_info_get")
    arm_cli = node.create_client(CommandBool, "/mavros/cmd/arming")
    mode_cli = node.create_client(SetMode, "/mavros/set_mode")
    param_cli = node.create_client(ParamSet, "/mavros/param/set")
    att_pub = node.create_publisher(AttitudeTarget, "/mavros/setpoint_raw/attitude", 10)
    man_pub = node.create_publisher(ManualControl, "/mavros/manual_control/send", 10)

    veh_fut = None
    arm_sent = False
    prestream_since = None
    offboard_sent = False
    land_sent = False
    no_horiz_param_sent = False
    ch5_pwm = 1000
    fault_injected = False
    fault_time = None
    observed_post_fault_modes = []
    dt_target = 1.0 / float(cfg["control_rate_hz"])

    try:
        t0 = time.monotonic()
        last = None
        while rclpy.ok() and time.monotonic() - t0 < max_s:
            rclpy.spin_once(node, timeout_sec=0.02)
            if veh_fut is None and veh_cli.service_is_ready():
                veh_fut = veh_cli.call_async(VehicleInfoGet.Request())
            elif veh_fut is not None and veh_fut.done():
                res = veh_fut.result()
                if res and res.vehicles:
                    identity[0] = identity_from_vehicle_info(res.vehicles[0])
                elif identity[0] is None or identity[0].firmware_version is None:
                    veh_fut = None  # Retry until PX4 finishes startup

            now = time.monotonic()
            if last is not None and now - last < dt_target:
                continue
            dt = dt_target if last is None else (now - last)
            last = now

            ages = {k: (now - samples[k][1] if k in samples else None) for k in ("state", "pose", "velocity", "estimator", "battery", "extended_state")}
            ages["rc"] = 0.05
            st = samples["state"][0] if "state" in samples else None
            pose = samples["pose"][0] if "pose" in samples else None
            vel = samples["velocity"][0] if "velocity" in samples else None
            est = samples["estimator"][0] if "estimator" in samples else None
            bat = samples["battery"][0] if "battery" in samples else None
            ext = samples["extended_state"][0] if "extended_state" in samples else None
            flags = {"attitude_status_flag": est.attitude_status_flag, "pos_vert_abs_status_flag": est.pos_vert_abs_status_flag, "velocity_vert_status_flag": est.velocity_vert_status_flag} if est else None

            # Orchestrate SITL arming, pre-stream, CH5 AUTO trigger, and fault scenarios.
            if sup.state == MissionV1State.READY and st is not None:
                if not st.armed and not arm_sent and arm_cli.service_is_ready():
                    arm_cli.call_async(CommandBool.Request(value=True))
                    arm_sent = True
                elif st.armed:
                    if prestream_since is None:
                        prestream_since = now
                    elif now - prestream_since >= 0.8 and ch5_pwm == 1000:
                        ch5_pwm = 1500  # Deliberate MANUAL -> AUTO trigger

            if scenario in ("land_no_horiz", "offboard_loss") and not no_horiz_param_sent and param_cli.service_is_ready():
                # Match physical YARI indoor config: GPS disabled (EKF2_GPS_CTRL=0) and COM_OBL_RC_ACT=4 (AUTO.LAND).
                param_cli.call_async(ParamSet.Request(param_id="EKF2_GPS_CTRL", value=ParamValue(integer_value=0, real_value=0.0)))
                param_cli.call_async(ParamSet.Request(param_id="COM_OBL_RC_ACT", value=ParamValue(integer_value=4, real_value=0.0)))
                no_horiz_param_sent = True

            if scenario in ("takeover", "offboard_loss"):
                mc = ManualControl()
                mc.x, mc.y, mc.z, mc.r = 0.0, 0.0, 0.0, 0.0
                man_pub.publish(mc)

            if sup.state == MissionV1State.AUTO_REQUESTED and not offboard_sent and mode_cli.service_is_ready():
                mode_cli.call_async(SetMode.Request(custom_mode="OFFBOARD"))
                offboard_sent = True

            if sup.state == MissionV1State.LAND and not land_sent and mode_cli.service_is_ready():
                mode_cli.call_async(SetMode.Request(custom_mode="AUTO.LAND"))
                land_sent = True

            if scenario == "takeover" and sup.state in (MissionV1State.TAKEOFF, MissionV1State.STABILIZE, MissionV1State.HOVER):
                if not fault_injected and pose is not None and sup.z_origin_m is not None and (pose.pose.position.z - sup.z_origin_m) > 0.4:
                    ch5_pwm = 1000  # Pilot CH5 takeover to MANUAL
                    fault_injected = True
                    fault_time = now
                    if mode_cli.service_is_ready():
                        mode_cli.call_async(SetMode.Request(custom_mode="MANUAL"))

            if scenario == "offboard_loss" and sup.state in (MissionV1State.HOVER, MissionV1State.STABILIZE):
                if not fault_injected and sup.hover_elapsed_s >= 1.0:
                    fault_injected = True
                    fault_time = now

            rec = sup.step(V1StepInput(
                now_s=now, dt_s=dt,
                fcu_connected=bool(st.connected) if st else False,
                armed=bool(st.armed) if st else False,
                px4_mode=st.mode if st else None,
                identity=identity[0], sample_ages=ages, estimator_flags=flags,
                z_m=pose.pose.position.z if pose else None,
                vz_m_s=vel.twist.linear.z if vel else None,
                battery_voltage_v=bat.voltage if bat else None,
                ch5_pwm=ch5_pwm,
                landed_state=ext.landed_state if ext else None,
            ))

            # Publish AttitudeTarget ONLY in isolated SITL ROS_DOMAIN_ID=76.
            stop_stream_for_loss = (scenario == "offboard_loss" and fault_injected)
            should_stream = (
                (sup.state == MissionV1State.READY and st is not None and st.armed)
                or sup.state in (MissionV1State.AUTO_REQUESTED, MissionV1State.TAKEOFF, MissionV1State.STABILIZE, MissionV1State.HOVER, MissionV1State.LAND)
            )
            if should_stream and not stop_stream_for_loss:
                msg = AttitudeTarget()
                msg.type_mask = ATTITUDE_THRUST_TYPE_MASK
                w, x, y, z = level_quaternion_from_yaw(0.0)
                msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = w, x, y, z
                # Pre-stream minimal idle thrust before takeoff; controller thrust in flight.
                msg.thrust = float(rec.thrust_output if rec.thrust_output is not None else cfg["thrust_min"])
                att_pub.publish(msg)

            if fault_injected and st is not None:
                if not observed_post_fault_modes or observed_post_fault_modes[-1] != st.mode:
                    observed_post_fault_modes.append(st.mode)
                post_fault_done = (
                    (scenario == "offboard_loss" and not st.armed and ext is not None and ext.landed_state == 1)
                    or (now - fault_time > (20.0 if scenario == "offboard_loss" else 4.0))
                )
                if post_fault_done:
                    break

            if scenario in ("mission", "land_no_horiz") and sup.state in (MissionV1State.COMPLETE, MissionV1State.ABORT):
                break

        alts = [r.rel_altitude_m for r in sup.records if r.rel_altitude_m is not None]
        res = {
            "scenario": scenario,
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "final_state": sup.state.value,
            "mission_completed": sup.mission_completed,
            "abort_reason": sup.abort_reason,
            "hover_timer_s": round(sup.hover_elapsed_s, 3),
            "max_rel_altitude_m": max(alts) if alts else None,
            "post_fault_px4_modes": observed_post_fault_modes,
            "final_px4_mode": samples["state"][0].mode if "state" in samples else None,
            "final_armed": bool(samples["state"][0].armed) if "state" in samples else None,
            "final_landed_state": int(samples["extended_state"][0].landed_state) if "extended_state" in samples else None,
            "physical_command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
            "events": sup.events,
            "record_count": len(sup.records),
            "records": [asdict(r) for r in sup.records],
        }
        out = Path(log_dir)
        out.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        log_path = out / f"sitl_v1_{scenario}_{ts}.json"
        log_path.write_text(json.dumps(res, indent=2))
        print(
            f"SITL_{scenario.upper()} state={res['final_state']} completed={res['mission_completed']} "
            f"hover={res['hover_timer_s']}s max_z={res['max_rel_altitude_m']}m "
            f"abort={res['abort_reason']} post_fault_modes={res['post_fault_px4_modes']} | Log: {log_path}"
        )
        return res
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--scenario", choices=("mission", "takeover", "offboard_loss", "land_no_horiz"), default="mission")
    parser.add_argument("--log-dir", default=str(ROOT / "logs"))
    parser.add_argument("--max-s", type=float, default=55.0)
    args = parser.parse_args()
    res = run_sitl_scenario(args.scenario, args.log_dir, args.max_s)
    if args.scenario in ("mission", "land_no_horiz"):
        return 0 if res["final_state"] == "COMPLETE" and res["mission_completed"] else 1
    return 0 if res["final_state"] == "ABORT" or res["post_fault_px4_modes"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
