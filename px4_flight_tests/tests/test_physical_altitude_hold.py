import json
import math
from pathlib import Path
import signal
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from scripts import physical_altitude_hold_controller as ctrl_script
from scripts.physical_altitude_hold_controller import (
    PhysicalControlLoop,
    TelemetrySnapshot,
    decode_mavlink_identity,
    identity_from_vehicle_info,
)
from src.physical_altitude_control import (
    ATTITUDE_THRUST_TYPE_MASK,
    COMMAND_TRANSMISSION_ENABLED,
    LANDED_STATE_IN_AIR,
    LANDED_STATE_ON_GROUND,
    AttitudeThrustSetpoint,
    FcuIdentity,
    LockedSetpointPublisher,
    PhysicalAltitudeStateMachine,
    VerticalThrustController,
    check_physical_readiness,
    level_quaternion_from_yaw,
    load_physical_config,
    normalize_quaternion,
    verify_fcu_identity,
    vertical_estimator_invalid,
)

PHYS_CFG = ROOT / "config/physical_altitude_hold_60s.json"
VALID_ID = FcuIdentity(firmware_version="1.17.0", autopilot=12, vehicle_type=2, sysid=1, compid=1)
OK_FLAGS = {
    "attitude_status_flag": True,
    "pos_vert_abs_status_flag": True,
    "velocity_vert_status_flag": True,
    "pos_horiz_rel_status_flag": False,
    "velocity_horiz_status_flag": False,
}


class PhysicalAltitudeHoldTests(unittest.TestCase):
    def test_command_transmission_lock_cannot_be_enabled_by_config(self):
        self.assertFalse(COMMAND_TRANSMISSION_ENABLED)
        cfg = load_physical_config(PHYS_CFG)
        ctrl = VerticalThrustController(cfg)
        out = ctrl.compute(z_target_m=1.0, z_current_m=0.0, vz_current_m_s=0.0, dt_s=0.03, telemetry_fresh=True)
        self.assertFalse(out.should_publish)
        self.assertFalse(out.transmission_enabled)
        self.assertIsNone(out.thrust)
        self.assertIn("locked", out.reason)

        pub = LockedSetpointPublisher(publisher_fn=lambda _sp: self.fail("publisher_fn must not be called"))
        self.assertFalse(pub.publish(AttitudeThrustSetpoint((1.0, 0.0, 0.0, 0.0), 0.5), out))
        self.assertEqual(pub.published_count, 0)
        self.assertEqual(pub.suppressed_count, 1)

        bad_cfg = dict(cfg, command_transmission_enabled=True)
        tmp = Path("/tmp/test_bad_phys_cfg.json")
        tmp.write_text(json.dumps(bad_cfg))
        try:
            with self.assertRaises(ValueError):
                load_physical_config(tmp)
        finally:
            tmp.unlink(missing_ok=True)

    def test_type_mask_and_quaternion_normalization(self):
        self.assertEqual(ATTITUDE_THRUST_TYPE_MASK, 7)
        q = normalize_quaternion(2.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(sum(v * v for v in q), 1.0, places=6)
        q_yaw = level_quaternion_from_yaw(math.pi / 2.0)
        self.assertAlmostEqual(q_yaw[0], math.sqrt(0.5), places=6)
        self.assertAlmostEqual(q_yaw[3], math.sqrt(0.5), places=6)
        with self.assertRaises(ValueError):
            normalize_quaternion(0.0, 0.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            normalize_quaternion(float("nan"), 0.0, 0.0, 1.0)

    def test_thrust_range_validation_and_ros_message_construction(self):
        sp = AttitudeThrustSetpoint(q_wxyz=(1.0, 0.0, 0.0, 0.0), thrust=0.5)
        self.assertEqual(sp.type_mask, 7)
        with self.assertRaises(ValueError):
            AttitudeThrustSetpoint(q_wxyz=(1.0, 0.0, 0.0, 0.0), thrust=1.2)
        with self.assertRaises(ValueError):
            AttitudeThrustSetpoint(q_wxyz=(1.0, 0.0, 0.0, 0.0), thrust=-0.1)

        import subprocess
        code = (
            "import sys; sys.path.insert(0, '.'); "
            "from src.physical_altitude_control import AttitudeThrustSetpoint; "
            "from scripts.physical_altitude_hold_controller import build_attitude_target_msg; "
            "sp = AttitudeThrustSetpoint(q_wxyz=(1.0, 0.0, 0.0, 0.0), thrust=0.5); "
            "msg = build_attitude_target_msg(sp); "
            "assert msg.type_mask == 7 and abs(msg.orientation.w - 1.0) < 1e-6 and abs(msg.thrust - 0.5) < 1e-6; "
            "print('ROS_ATTITUDE_TARGET_OK')"
        )
        res = subprocess.run(
            ["bash", "-c", f"source /opt/ros/jazzy/setup.bash && python3 -c {json.dumps(code)}"],
            cwd=str(ROOT), capture_output=True, text=True, check=False,
        )
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("ROS_ATTITUDE_TARGET_OK", res.stdout)

    def test_f01_f07_fail_closed_slew_saturation_and_anti_windup(self):
        cfg = load_physical_config(PHYS_CFG)
        self.assertFalse(cfg["hover_thrust_calibrated"])
        ctrl = VerticalThrustController(cfg, allow_synthetic_eval=True)

        # Upward slew-rate limit: first step establishes prev_thrust, second is slew-limited
        first = ctrl.compute(z_target_m=0.0, z_current_m=0.0, vz_current_m_s=0.0, dt_s=0.1, telemetry_fresh=True)
        self.assertAlmostEqual(first.thrust, cfg["hover_thrust_reference"], places=4)
        up = ctrl.compute(z_target_m=5.0, z_current_m=0.0, vz_current_m_s=0.0, dt_s=0.1, telemetry_fresh=True)
        self.assertTrue(up.slew_limited)
        self.assertAlmostEqual(up.thrust - first.thrust, cfg["max_thrust_slew_rate_per_s"] * 0.1, places=5)

        # Downward slew-rate limit
        down = ctrl.compute(z_target_m=-5.0, z_current_m=0.0, vz_current_m_s=0.0, dt_s=0.1, telemetry_fresh=True)
        self.assertTrue(down.slew_limited)
        self.assertAlmostEqual(up.thrust - down.thrust, cfg["max_thrust_slew_rate_per_s"] * 0.1, places=5)

        # Saturation + anti-windup
        for _ in range(100):
            sat = ctrl.compute(z_target_m=10.0, z_current_m=0.0, vz_current_m_s=0.0, dt_s=0.1, telemetry_fresh=True)
        self.assertTrue(sat.saturated)
        self.assertEqual(sat.thrust, cfg["thrust_max"])
        self.assertLessEqual(abs(ctrl.integral), cfg["integral_limit"])

        # F-01: Telemetry timeout / invalid input NEVER produces publishable zero thrust
        to = ctrl.compute(z_target_m=1.0, z_current_m=0.5, vz_current_m_s=0.0, dt_s=0.05, telemetry_fresh=False)
        self.assertFalse(to.should_publish)
        self.assertIsNone(to.thrust)
        self.assertEqual(ctrl.integral, 0.0)
        self.assertIsNone(ctrl.prev_thrust)

        inv = ctrl.compute(z_target_m=float("nan"), z_current_m=0.5, vz_current_m_s=0.0, dt_s=0.05, telemetry_fresh=True)
        self.assertFalse(inv.should_publish)
        self.assertIsNone(inv.thrust)

    def test_f04_f06_battery_timeout_and_fcu_identity_verification(self):
        cfg = load_physical_config(PHYS_CFG)
        self.assertEqual(cfg["battery_timeout_s"], 4.0)

        # Normal (1.5s), delayed (2.05s, 3.9s) battery telemetry pass; stale (4.1s) fails
        for age, expect_ok in ((1.5, True), (2.05, True), (3.9, True), (4.1, False)):
            reasons = check_physical_readiness(
                fcu_connected=True, armed=False, mode="MANUAL", identity=VALID_ID,
                expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2,
                sample_ages={"state": 0.1, "pose": 0.05, "velocity": 0.05, "estimator": 0.1, "battery": age},
                timeouts={"state": 2.0, "pose": 0.25, "velocity": 0.25, "estimator": 2.0, "battery": cfg["battery_timeout_s"]},
                estimator_flags=OK_FLAGS, z_value=2.3, vz_value=0.0,
                battery_voltage_v=23.6, min_battery_voltage_v=21.6, max_battery_voltage_v=25.5,
            )
            self.assertEqual(reasons == [], expect_ok)

        # F-06: Missing or mismatched identity rejected
        self.assertTrue(verify_fcu_identity(None, expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2))
        self.assertTrue(verify_fcu_identity(FcuIdentity("1.16.0", 12, 2), expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2))
        self.assertTrue(verify_fcu_identity(FcuIdentity("1.17.0", 3, 2), expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2))

        # Decode HEARTBEAT + AUTOPILOT_VERSION payloads
        hb_bytes = struct.pack("<IBBBBB", 65536, 2, 12, 81, 3, 3) + b"\x00" * 15
        hb_words = list(struct.unpack("<3Q", hb_bytes))
        ident = decode_mavlink_identity(0, hb_words, 1, 1, None)
        av_bytes = struct.pack("<QI", 0, (1 << 24) | (17 << 16)) + b"\x00" * 12
        av_words = list(struct.unpack("<3Q", av_bytes))
        ident = decode_mavlink_identity(148, av_words, 1, 1, ident)
        self.assertEqual(verify_fcu_identity(ident, expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2), [])

        # Horizontal estimator invalid does NOT reject; vertical/attitude invalid DOES reject
        self.assertFalse(vertical_estimator_invalid(OK_FLAGS))
        for bad_key in ("attitude_status_flag", "pos_vert_abs_status_flag", "velocity_vert_status_flag"):
            self.assertTrue(vertical_estimator_invalid(dict(OK_FLAGS, **{bad_key: False})))

    def test_f02_f03_f05_descent_continuous_loop_and_timeouts(self):
        cfg = load_physical_config(PHYS_CFG)
        loop = PhysicalControlLoop(cfg)
        snap = lambda now, z, vz, mode="MANUAL", armed=False, landed=LANDED_STATE_ON_GROUND, ext_age=0.1: TelemetrySnapshot(
            now=now, fcu_connected=True, armed=armed, mode=mode, identity=VALID_ID,
            sample_ages={"state": 0.05, "pose": 0.02, "velocity": 0.02, "estimator": 0.1, "battery": 1.0},
            estimator_flags=OK_FLAGS, z=z, vz=vz, yaw_rad=0.0, battery_voltage_v=23.6,
            landed_state=landed, extended_state_age_s=ext_age,
        )

        # Preflight soak -> takeoff -> hover -> descend -> touchdown_confirmed -> complete (ZERO published!)
        self.assertEqual(loop.step_once(snap(0.0, 2.0, 0.0)), "preflight")
        self.assertEqual(loop.step_once(snap(0.6, 2.0, 0.0)), "takeoff")
        self.assertEqual(loop.step_once(snap(0.68, 2.1, 0.1, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "takeoff")
        self.assertEqual(loop.step_once(snap(0.75, 3.0, 0.0, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "hover")
        # Stay within 0.10s steps or test hold completion: jump hold_since directly via valid 0.05s steps at 60.8s
        loop.sm.hold_since = 0.75
        self.assertEqual(loop.step_once(snap(0.80, 3.02, 0.0, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "hover")
        loop.sm.hold_since = -60.0
        self.assertEqual(loop.step_once(snap(0.85, 3.02, 0.0, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "descend")
        # H-02: False touchdown (z_rel<=0.15 but LANDED_STATE_IN_AIR) must NOT complete!
        self.assertEqual(loop.step_once(snap(0.90, 2.05, 0.0, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "descend")
        self.assertEqual(loop.step_once(snap(0.95, 2.05, 0.0, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "descend")
        loop.sm.descend_settled_since = 0.0
        self.assertEqual(loop.step_once(snap(1.00, 2.05, 0.0, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "descend")
        self.assertTrue(loop.sm.descent_threshold_reached)
        self.assertFalse(loop.sm.touchdown_confirmed)
        # Missing / stale extended_state must NOT complete
        self.assertEqual(loop.step_once(snap(1.05, 2.05, 0.0, "OFFBOARD", True, None, None)), "descend")
        self.assertEqual(loop.step_once(snap(1.10, 2.05, 0.0, "OFFBOARD", True, LANDED_STATE_ON_GROUND, 2.0)), "descend")
        # Delayed valid touchdown confirmation -> complete
        self.assertEqual(loop.step_once(snap(1.15, 2.05, 0.0, "OFFBOARD", True, LANDED_STATE_ON_GROUND, 0.1)), "complete")
        self.assertTrue(loop.sm.touchdown_confirmed)
        self.assertEqual(loop.publisher.published_count, 0)
        self.assertGreater(loop.publisher.suppressed_count, 0)

        # F-05 & H-02: Descent timeout without touchdown -> landing_unconfirmed_timeout
        sm_to = PhysicalAltitudeStateMachine(cfg)
        sm_to.update_origin_soak(0.0, 2.0, 0.0)
        sm_to.update_origin_soak(0.6, 2.0, 0.0)
        sm_to.step_flight(now=0.65, dt_s=0.05, z=3.0, vz=0.0, mode="OFFBOARD", armed=True, telemetry_fresh=True, estimator_ok=True, stop_requested=False)
        sm_to.hold_since = -60.0
        sm_to.step_flight(now=0.70, dt_s=0.05, z=3.0, vz=0.0, mode="OFFBOARD", armed=True, telemetry_fresh=True, estimator_ok=True, stop_requested=False)
        sm_to.descend_settled_since = -1.0
        sm_to.step_flight(now=0.75, dt_s=0.05, z=2.05, vz=0.0, mode="OFFBOARD", armed=True, telemetry_fresh=True, estimator_ok=True, stop_requested=False, landed_state=LANDED_STATE_IN_AIR, extended_state_age_s=0.1)
        res = sm_to.step_flight(now=95.0, dt_s=0.05, z=2.05, vz=0.0, mode="OFFBOARD", armed=True, telemetry_fresh=True, estimator_ok=True, stop_requested=False, landed_state=LANDED_STATE_IN_AIR, extended_state_age_s=0.1)
        self.assertEqual(res, "aborted")
        self.assertEqual(sm_to.abort_reason, "landing_unconfirmed_timeout")

        # F-05: Phase timeouts in takeoff and hover
        for target_phase, t_fail, z_val in (("takeoff", 91.0, 2.2), ("hover", 96.0, 3.0)):
            sm = PhysicalAltitudeStateMachine(cfg)
            sm.update_origin_soak(0.0, 2.0, 0.0)
            sm.update_origin_soak(0.6, 2.0, 0.0)
            if target_phase == "hover":
                sm.step_flight(now=0.65, dt_s=0.05, z=3.0, vz=0.0, mode="OFFBOARD", armed=True, telemetry_fresh=True, estimator_ok=True, stop_requested=False)
            res = sm.step_flight(now=t_fail, dt_s=0.05, z=z_val, vz=0.0, mode="OFFBOARD", armed=True, telemetry_fresh=True, estimator_ok=True, stop_requested=False)
            self.assertEqual(res, "aborted")
            self.assertIn("timeout", sm.abort_reason)

        # H-01: Timer-stall protection (0.10s passes; 0.24s, 0.5s, 1.0s, 5.0s abort & suppress publish)
        ctrl_stall = VerticalThrustController(cfg, allow_synthetic_eval=True)
        ok_out = ctrl_stall.compute(z_target_m=1.0, z_current_m=0.5, vz_current_m_s=0.0, dt_s=0.10, telemetry_fresh=True)
        self.assertTrue(ok_out.should_publish)
        for stall_dt in (0.24, 0.5, 1.0, 5.0):
            ctrl_stall.compute(z_target_m=1.0, z_current_m=0.5, vz_current_m_s=0.0, dt_s=0.05, telemetry_fresh=True)
            out_s = ctrl_stall.compute(z_target_m=1.0, z_current_m=0.5, vz_current_m_s=0.0, dt_s=stall_dt, telemetry_fresh=True)
            self.assertFalse(out_s.should_publish)
            self.assertIsNone(out_s.thrust)
            self.assertIsNone(ctrl_stall.prev_thrust)

            l_stall = PhysicalControlLoop(cfg)
            l_stall.step_once(snap(0.0, 2.0, 0.0))
            l_stall.step_once(snap(0.6, 2.0, 0.0))
            self.assertEqual(l_stall.step_once(snap(0.6 + stall_dt, 2.1, 0.0, "OFFBOARD", True, LANDED_STATE_IN_AIR)), "aborted")
            self.assertEqual(l_stall.publisher.published_count, 0)

        # H-03: Heartbeat-only identity (no AUTOPILOT_VERSION) fails closed
        class FakeInfo:
            def __init__(self, avail):
                self.available_info = avail
                self.autopilot = 12
                self.type = 2
                self.sysid = 1
                self.compid = 1
                self.flight_sw_version = (1 << 24) | (17 << 16)
        hb_only = identity_from_vehicle_info(FakeInfo(1))
        self.assertIsNotNone(hb_only)
        self.assertIsNone(hb_only.firmware_version)
        self.assertTrue(verify_fcu_identity(hb_only, expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2))
        both = identity_from_vehicle_info(FakeInfo(3))
        self.assertEqual(verify_fcu_identity(both, expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2), [])

        # Signal abort
        ctrl_script.STOP_REQUESTED = False
        ctrl_script.handle_signal(signal.SIGTERM, None)
        self.assertTrue(ctrl_script.STOP_REQUESTED)
        ctrl_script.STOP_REQUESTED = False


if __name__ == "__main__":
    unittest.main()
