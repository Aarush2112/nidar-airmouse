#!/usr/bin/env python3
"""Dedicated physical YARI props-off timed arming/disarming bench-test utility.

Reuses BenchArmDisarmSupervisor from bench_arm_disarm_test.py.
Safety:
- Requires explicit --confirm-props-off-and-secured acknowledgement.
- Rejects SITL ROS_DOMAIN_ID=76; enforces physical FCU identity (PX4 1.17.0).
- Verifies MANUAL mode, ON_GROUND, 6S battery [21.6, 25.5] V, and vertical estimator.
- Never sends throttle, takeoff, or AttitudeTarget commands; COMMAND_TRANSMISSION_ENABLED=False.
"""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "src"
SCRIPTS_DIR = ROOT / "scripts"
for d in (SRC_DIR, SCRIPTS_DIR):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))

from autonomous_flight_v1 import load_baro_v1_config  # noqa: E402
from bench_arm_disarm_test import BenchArmDisarmSupervisor, BenchArmInput, BenchArmState  # noqa: E402
from physical_altitude_control import (  # noqa: E402
    COMMAND_TRANSMISSION_ENABLED,
    LANDED_STATE_ON_GROUND,
    verify_fcu_identity,
    vertical_estimator_invalid,
)
from physical_altitude_hold_controller import decode_mavlink_identity, identity_from_vehicle_info  # noqa: E402


def validate_physical_bench_preflight(
    cfg: dict,
    *,
    confirmed_props_off: bool,
    ros_domain_id: str | None,
    fcu_connected: bool,
    armed: bool,
    mode: str | None,
    landed_state: int | None,
    battery_voltage_v: float | None,
    estimator_flags: dict | None,
    identity,
) -> list[str]:
    """Return list of preflight blocking reasons (empty if safe for props-off bench test)."""
    reasons: list[str] = []
    if COMMAND_TRANSMISSION_ENABLED is not False:
        reasons.append("COMMAND_TRANSMISSION_ENABLED must remain False")
    if not confirmed_props_off:
        reasons.append("operator confirmation (--confirm-props-off-and-secured) required")
    if ros_domain_id == "76":
        reasons.append("refusing physical bench test in SITL ROS_DOMAIN_ID=76")
    if not fcu_connected:
        reasons.append("FCU not connected")
    if armed:
        reasons.append("FCU already armed at start of bench test")
    if mode != "MANUAL":
        reasons.append(f"FCU mode must be MANUAL (got {mode})")
    if landed_state != LANDED_STATE_ON_GROUND:
        reasons.append(f"vehicle must be ON_GROUND (landed_state={landed_state})")
    if battery_voltage_v is None or not (cfg["min_battery_voltage_v"] <= battery_voltage_v <= cfg["max_battery_voltage_v"]):
        reasons.append(f"battery voltage {battery_voltage_v} V outside 6S range [{cfg['min_battery_voltage_v']}, {cfg['max_battery_voltage_v']}]")
    if vertical_estimator_invalid(estimator_flags):
        reasons.append("vertical/attitude estimator flags invalid")
    reasons.extend(verify_fcu_identity(
        identity,
        expected_firmware=cfg["expected_firmware_version"],
        expected_autopilot=int(cfg["expected_autopilot"]),
        expected_vehicle_type=int(cfg["expected_vehicle_type"]),
    ))
    return reasons


def run_physical_bench_test(cfg_path: str, log_dir: str, *, hold_s: float, confirmed_props_off: bool) -> int:
    if not confirmed_props_off:
        raise RuntimeError("Operator must pass --confirm-props-off-and-secured")
    if os.environ.get("ROS_DOMAIN_ID") == "76":
        raise RuntimeError("Refusing physical bench test in SITL ROS_DOMAIN_ID=76")
    if COMMAND_TRANSMISSION_ENABLED is not False:
        raise RuntimeError("COMMAND_TRANSMISSION_ENABLED must remain False")

    cfg = load_baro_v1_config(cfg_path)

    import rclpy
    from mavros_msgs.msg import EstimatorStatus, ExtendedState, Mavlink, State
    from mavros_msgs.srv import CommandBool, CommandLong, VehicleInfoGet
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState

    rclpy.init()
    node = Node("nidar_physical_bench_arm_disarm")
    samples = {}
    identity = [None]

    state_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(State, "/mavros/state", lambda m: samples.__setitem__("state", (m, time.monotonic())), state_qos)
    node.create_subscription(BatteryState, "/mavros/battery", lambda m: samples.__setitem__("battery", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(ExtendedState, "/mavros/extended_state", lambda m: samples.__setitem__("ext", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(EstimatorStatus, "/mavros/estimator_status", lambda m: samples.__setitem__("est", (m, time.monotonic())), qos_profile_sensor_data)
    node.create_subscription(Mavlink, "/mavros/mavlink/from", lambda m: identity.__setitem__(0, decode_mavlink_identity(m.msgid, list(m.payload64), m.sysid, m.compid, identity[0])), qos_profile_sensor_data)

    veh_cli = node.create_client(VehicleInfoGet, "/mavros/vehicle_info_get")
    arm_cli = node.create_client(CommandBool, "/mavros/cmd/arming")
    cmd_cli = node.create_client(CommandLong, "/mavros/cmd/command")

    try:
        # Step 1: Collect fresh telemetry + FCU identity (up to 6 s)
        veh_fut = None
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < 6.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if veh_fut is None and veh_cli.service_is_ready():
                veh_fut = veh_cli.call_async(VehicleInfoGet.Request())
            elif veh_fut is not None and veh_fut.done() and veh_fut.result() and veh_fut.result().vehicles:
                identity[0] = identity_from_vehicle_info(veh_fut.result().vehicles[0])
            if identity[0] is not None and identity[0].firmware_version is not None and all(k in samples for k in ("state", "battery", "ext", "est")):
                break

        st = samples["state"][0] if "state" in samples else None
        bat = samples["battery"][0] if "battery" in samples else None
        ext = samples["ext"][0] if "ext" in samples else None
        est = samples["est"][0] if "est" in samples else None
        est_flags = {
            "attitude_status_flag": est.attitude_status_flag,
            "pos_vert_abs_status_flag": est.pos_vert_abs_status_flag,
            "velocity_vert_status_flag": est.velocity_vert_status_flag,
        } if est else None

        reasons = validate_physical_bench_preflight(
            cfg,
            confirmed_props_off=confirmed_props_off,
            ros_domain_id=os.environ.get("ROS_DOMAIN_ID"),
            fcu_connected=bool(st.connected) if st else False,
            armed=bool(st.armed) if st else False,
            mode=st.mode if st else None,
            landed_state=int(ext.landed_state) if ext else None,
            battery_voltage_v=float(bat.voltage) if bat else None,
            estimator_flags=est_flags,
            identity=identity[0],
        )
        if not arm_cli.wait_for_service(timeout_sec=2.0):
            reasons.append("/mavros/cmd/arming service unavailable")

        prearm_ack = None
        if not reasons and cmd_cli.wait_for_service(timeout_sec=2.0):
            pfut = cmd_cli.call_async(CommandLong.Request(command=401))
            rclpy.spin_until_future_complete(node, pfut, timeout_sec=2.0)
            if pfut.result() is not None:
                prearm_ack = {"success": bool(pfut.result().success), "result": int(pfut.result().result)}

        sup = BenchArmDisarmSupervisor(hold_seconds=hold_s, request_timeout_s=5.0, state_timeout_s=2.0)
        acks = []
        arm_fut = None
        disarm_fut = None

        if not reasons:
            loop_t0 = time.monotonic()
            while rclpy.ok() and time.monotonic() - loop_t0 < 15.0:
                rclpy.spin_once(node, timeout_sec=0.03)
                now = time.monotonic()
                st_cur, st_ts = samples["state"]
                arm_acc = None
                if arm_fut is not None and arm_fut.done() and arm_fut.result() is not None:
                    r = arm_fut.result()
                    arm_acc = bool(r.success)
                    acks.append({"t": round(now, 3), "cmd": "ARM", "success": bool(r.success), "result": int(r.result)})
                    arm_fut = None
                disarm_acc = None
                if disarm_fut is not None and disarm_fut.done() and disarm_fut.result() is not None:
                    r = disarm_fut.result()
                    disarm_acc = bool(r.success)
                    acks.append({"t": round(now, 3), "cmd": "DISARM", "success": bool(r.success), "result": int(r.result)})
                    disarm_fut = None

                bstate, cmd = sup.step(BenchArmInput(
                    now_s=now,
                    fcu_connected=bool(st_cur.connected),
                    armed=bool(st_cur.armed),
                    px4_mode=st_cur.mode,
                    state_age_s=now - st_ts,
                    arm_cmd_accepted=arm_acc,
                    disarm_cmd_accepted=disarm_acc,
                ))
                if cmd == "ARM":
                    arm_fut = arm_cli.call_async(CommandBool.Request(value=True))
                elif cmd == "DISARM":
                    disarm_fut = arm_cli.call_async(CommandBool.Request(value=False))
                if bstate in (BenchArmState.COMPLETE, BenchArmState.ABORT):
                    break

        st_final = samples["state"][0] if "state" in samples else None
        report = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "command_transmission_enabled": COMMAND_TRANSMISSION_ENABLED,
            "preflight_reasons": reasons,
            "prearm_check_ack": prearm_ack,
            "final_bench_state": "ABORTED_PREFLIGHT" if reasons else sup.state.value,
            "hold_elapsed_s": round(sup.hold_elapsed_s, 3),
            "abort_reason": sup.abort_reason,
            "acks": acks,
            "events": sup.events,
            "final_fcu_state": {
                "connected": bool(st_final.connected) if st_final else False,
                "armed": bool(st_final.armed) if st_final else None,
                "mode": st_final.mode if st_final else None,
            },
        }
        out = Path(log_dir)
        out.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        lp = out / f"physical_bench_arm_disarm_{ts}.json"
        lp.write_text(json.dumps(report, indent=2))
        print("PHYSICAL_BENCH_ARM_REPORT:", json.dumps(report, indent=2))
        print("LOG_PATH:", lp)
        return 0 if (not reasons and sup.state == BenchArmState.COMPLETE and report["final_fcu_state"]["armed"] is False) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--confirm-props-off-and-secured", action="store_true", help="Operator confirms propellers removed and aircraft secured")
    parser.add_argument("--config", default=str(ROOT / "config/baro_altitude_hold_10s.json"))
    parser.add_argument("--log-dir", default=str(ROOT / "logs"))
    parser.add_argument("--hold-s", type=float, default=3.0)
    args = parser.parse_args()
    return run_physical_bench_test(args.config, args.log_dir, hold_s=args.hold_s, confirmed_props_off=args.confirm_props_off_and_secured)


if __name__ == "__main__":
    raise SystemExit(main())
