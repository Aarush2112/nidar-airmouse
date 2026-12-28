"""Automated tests for Autonomous Flight V1 (barometer-only, RC AUTO trigger)."""

from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "src"
CFG_PATH = ROOT / "config" / "baro_altitude_hold_10s.json"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from autonomous_flight_v1 import (  # noqa: E402
    AutonomousFlightV1Supervisor,
    MissionV1State,
    V1StepInput,
    load_baro_v1_config,
    load_sitl_baro_v1_config,
    run_v1_simulation,
)
from physical_altitude_control import (  # noqa: E402
    COMMAND_TRANSMISSION_ENABLED,
    FcuIdentity,
    LANDED_STATE_IN_AIR,
    LANDED_STATE_ON_GROUND,
)


def _ident() -> FcuIdentity:
    return FcuIdentity("1.17.0", 12, 2, 1, 1)


def _ages(**overrides) -> dict[str, float | None]:
    base = {
        "state": 0.05,
        "pose": 0.03,
        "velocity": 0.03,
        "estimator": 0.05,
        "battery": 0.1,
        "extended_state": 0.05,
        "rc": 0.05,
    }
    base.update(overrides)
    return base


def _flags(valid: bool = True) -> dict:
    return {
        "attitude_status_flag": valid,
        "pos_vert_abs_status_flag": valid,
        "velocity_vert_status_flag": valid,
    }


def _inp(**overrides) -> V1StepInput:
    base = dict(
        now_s=100.0,
        dt_s=0.05,
        fcu_connected=True,
        armed=False,
        px4_mode="MANUAL",
        identity=_ident(),
        sample_ages=_ages(),
        estimator_flags=_flags(True),
        z_m=10.0,
        vz_m_s=0.0,
        battery_voltage_v=23.6,
        ch5_pwm=1000,
        landed_state=LANDED_STATE_ON_GROUND,
    )
    base.update(overrides)
    return V1StepInput(**base)


def _bring_to_ready(sup: AutonomousFlightV1Supervisor) -> float:
    t = 100.0
    for _ in range(15):
        t += 0.05
        sup.step(_inp(now_s=t, ch5_pwm=1000, armed=False, px4_mode="MANUAL"))
    assert sup.state == MissionV1State.READY
    return t


def test_config_and_full_simulation_complete():
    assert COMMAND_TRANSMISSION_ENABLED is False
    cfg = load_baro_v1_config(CFG_PATH)
    assert cfg["external_lidar_required"] is False
    assert cfg["tf02_pro_required"] is False
    assert cfg["hover_seconds"] == 10.0

    sim = run_v1_simulation(CFG_PATH)
    assert sim["final_state"] == "COMPLETE"
    assert sim["mission_completed"] is True
    assert sim["abort_reason"] is None
    assert sim["hover_timer_s"] >= 10.0
    assert 0.85 <= sim["max_rel_altitude_m"] <= 1.20
    assert sim["published_count"] == 0
    assert sim["command_transmission_enabled"] is False


def test_prevents_takeoff_on_startup_if_switch_already_in_auto():
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    t = 100.0
    for _ in range(20):
        t += 0.05
        sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="MANUAL"))
    assert sup.state == MissionV1State.IDLE


def test_rejects_auto_trigger_while_disarmed():
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    t = _bring_to_ready(sup)
    sup.step(_inp(now_s=t + 0.05, ch5_pwm=1500, armed=False, px4_mode="OFFBOARD"))
    assert sup.state == MissionV1State.READY
    # Must return to MANUAL before re-trying after arming.
    sup.step(_inp(now_s=t + 0.10, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD"))
    assert sup.state == MissionV1State.READY


def test_deliberate_rc_auto_trigger_stabilize_hover_land_and_no_repeat():
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    t = _bring_to_ready(sup)
    assert sup.z_origin_m == 10.0

    # Arm in MANUAL, then switch CH5 -> AUTO (1500 us)
    t += 0.05
    sup.step(_inp(now_s=t, ch5_pwm=1000, armed=True, px4_mode="MANUAL"))
    t += 0.05
    sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD"))
    assert sup.state == MissionV1State.AUTO_REQUESTED

    t += 0.05
    sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD"))
    assert sup.state == MissionV1State.TAKEOFF

    # Enter tolerance at 1.0 m rel (11.0 m abs), but high vz -> must stay in STABILIZE
    t += 0.05
    sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD", z_m=11.0, vz_m_s=0.35, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.STABILIZE
    assert sup.hover_elapsed_s == 0.0

    # Settle vz <= 0.15 for settle_s (0.5 s) -> HOVER starts
    for _ in range(12):
        t += 0.05
        sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD", z_m=11.0, vz_m_s=0.0, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.HOVER

    # Complete 10 s hover -> transitions to LAND
    for _ in range(205):
        t += 0.05
        sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD", z_m=11.0, vz_m_s=0.0, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.LAND

    # Barometer at ground alone (still IN_AIR, still armed) must NOT complete
    t += 0.05
    sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD", z_m=10.02, vz_m_s=0.0, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.LAND

    # PX4 confirms ON_GROUND + disarms -> COMPLETE
    t += 0.05
    sup.step(_inp(now_s=t, ch5_pwm=1500, armed=False, px4_mode="AUTO.LAND", z_m=10.02, vz_m_s=0.0, landed_state=LANDED_STATE_ON_GROUND))
    assert sup.state == MissionV1State.COMPLETE
    assert sup.mission_completed is True

    # Cannot auto-repeat while switch stays in AUTO
    t += 0.05
    sup.step(_inp(now_s=t, ch5_pwm=1500, armed=True, px4_mode="OFFBOARD", z_m=10.02, vz_m_s=0.0))
    assert sup.state == MissionV1State.COMPLETE


def test_hover_tolerance_violation_aborts():
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    t = _bring_to_ready(sup)
    for armed, mode, ch5, z in [(True, "MANUAL", 1000, 10.0), (True, "OFFBOARD", 1500, 10.0), (True, "OFFBOARD", 1500, 10.0)]:
        t += 0.05
        sup.step(_inp(now_s=t, armed=armed, px4_mode=mode, ch5_pwm=ch5, z_m=z, landed_state=LANDED_STATE_IN_AIR))
    for _ in range(14):
        t += 0.05
        sup.step(_inp(now_s=t, armed=True, px4_mode="OFFBOARD", ch5_pwm=1500, z_m=11.0, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.HOVER

    # Exceed ±0.20 m tolerance -> ABORT
    t += 0.05
    sup.step(_inp(now_s=t, armed=True, px4_mode="OFFBOARD", ch5_pwm=1500, z_m=11.25, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.ABORT
    assert "hover_tolerance_violated" in sup.abort_reason


@pytest.mark.parametrize(
    "fault_kw,expected_sub",
    [
        ({"ch5_pwm": 1000}, "pilot_rc_takeover"),
        ({"ch5_pwm": 2000}, "pilot_rc_takeover"),
        ({"sample_ages": _ages(rc=1.0)}, "rc_signal_lost"),
        ({"fcu_connected": False}, "FCU disconnected"),
        ({"sample_ages": _ages(pose=0.9)}, "pose telemetry"),
        ({"estimator_flags": _flags(False)}, "estimator"),
        ({"dt_s": 0.25}, "control_loop_dt_stall"),
        ({"armed": False}, "unexpected_disarm"),
        ({"px4_mode": "MANUAL"}, "unexpected_mode_change"),
    ],
)
def test_inflight_failsafe_aborts(fault_kw, expected_sub):
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    t = _bring_to_ready(sup)
    for armed, mode, ch5 in [(True, "MANUAL", 1000), (True, "OFFBOARD", 1500), (True, "OFFBOARD", 1500)]:
        t += 0.05
        sup.step(_inp(now_s=t, armed=armed, px4_mode=mode, ch5_pwm=ch5, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.TAKEOFF

    t += 0.05
    kw = dict(now_s=t, armed=True, px4_mode="OFFBOARD", ch5_pwm=1500, landed_state=LANDED_STATE_IN_AIR)
    kw.update(fault_kw)
    sup.step(_inp(**kw))
    assert sup.state == MissionV1State.ABORT
    assert expected_sub in sup.abort_reason


def test_controller_restart_during_active_offboard_flight_aborts():
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    sup.step(_inp(now_s=100.0, armed=True, px4_mode="OFFBOARD", ch5_pwm=1500, z_m=10.8, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.ABORT
    assert sup.abort_reason == "controller_started_during_active_offboard_flight"


def test_sitl_and_physical_configs_are_strictly_separated():
    sitl_cfg_path = ROOT / "config" / "sitl_baro_altitude_hold_10s.json"
    sitl_cfg = load_sitl_baro_v1_config(sitl_cfg_path)
    assert sitl_cfg["ros_domain_id"] == 76
    assert "127.0.0.1:14540" in sitl_cfg["fcu_url"]
    with pytest.raises(ValueError):
        load_baro_v1_config(sitl_cfg_path)
    with pytest.raises(ValueError):
        load_sitl_baro_v1_config(CFG_PATH)


def test_land_phase_ramps_below_origin_and_tolerates_baro_touchdown_drift():
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    t = _bring_to_ready(sup)
    for armed, mode, ch5 in [(True, "MANUAL", 1000), (True, "OFFBOARD", 1500), (True, "OFFBOARD", 1500)]:
        t += 0.05
        sup.step(_inp(now_s=t, armed=armed, px4_mode=mode, ch5_pwm=ch5, landed_state=LANDED_STATE_IN_AIR))
    for _ in range(215):
        t += 0.05
        sup.step(_inp(now_s=t, armed=True, px4_mode="OFFBOARD", ch5_pwm=1500, z_m=11.0, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.LAND
    # Descend past z_origin (baro drift -0.45 m) -> z_ref drops below z_origin and does not abort.
    for _ in range(180):
        t += 0.05
        rec = sup.step(_inp(now_s=t, armed=True, px4_mode="AUTO.LAND", ch5_pwm=1500, z_m=9.55, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.LAND
    assert sup.z_ref_m < sup.z_origin_m
    assert rec.thrust_output < cfg["hover_thrust_reference"]


def test_land_phase_allows_negative_baro_drift_without_false_abort():
    cfg = load_baro_v1_config(CFG_PATH)
    sup = AutonomousFlightV1Supervisor(cfg, allow_synthetic_eval=True)
    t = _bring_to_ready(sup)
    for armed, mode, ch5 in [(True, "MANUAL", 1000), (True, "OFFBOARD", 1500), (True, "OFFBOARD", 1500)]:
        t += 0.05
        sup.step(_inp(now_s=t, armed=armed, px4_mode=mode, ch5_pwm=ch5, landed_state=LANDED_STATE_IN_AIR))
    for _ in range(215):
        t += 0.05
        sup.step(_inp(now_s=t, armed=True, px4_mode="OFFBOARD", ch5_pwm=1500, z_m=11.0, landed_state=LANDED_STATE_IN_AIR))
    assert sup.state == MissionV1State.LAND
    # Negative baro drift (-0.80 m) during AUTO.LAND must not abort; PX4 disarm completes mission.
    t += 0.05
    sup.step(_inp(now_s=t, armed=False, px4_mode="AUTO.LAND", ch5_pwm=1500, z_m=9.20, landed_state=LANDED_STATE_ON_GROUND))
    assert sup.state == MissionV1State.COMPLETE
    assert sup.mission_completed is True


def test_hover_characterization_summary_ignores_disarmed_ground_samples():
    sys.path.insert(0, str(ROOT / "scripts"))
    from hover_characterization_logger import summarize_hover_samples

    samples = [
        {"armed": False, "landed_state": 1, "ch3_norm": 0.0, "vz_m_s": 0.0, "battery_voltage_v": 16.5, "battery_current_a": 0.5},
        {"armed": True, "landed_state": 2, "ch3_norm": 0.44, "vz_m_s": 0.05, "battery_voltage_v": 15.8, "battery_current_a": 14.0},
        {"armed": True, "landed_state": 2, "ch3_norm": 0.46, "vz_m_s": -0.04, "battery_voltage_v": 15.7, "battery_current_a": 14.5},
    ]
    summary = summarize_hover_samples(samples)
    assert summary["sample_count"] == 3
    assert summary["hover_sample_count"] == 2
    assert summary["estimated_hover_throttle_norm"] == 0.45
    assert summary["min_battery_voltage_v"] == 15.7
    assert summary["battery_voltage_in_6s_range"] is False
    assert summary["command_transmission_enabled"] is False


def test_6s_battery_protection_rejects_4s_and_overvoltage(tmp_path):
    import json
    from physical_altitude_control import check_physical_readiness

    cfg = load_baro_v1_config(CFG_PATH)
    assert cfg["expected_battery_cells"] == 6
    assert cfg["min_battery_voltage_v"] == 21.6
    assert cfg["max_battery_voltage_v"] == 25.5

    # Reject 4S config or 14.8 V threshold
    for bad_patch in ({"expected_battery_cells": 4}, {"min_battery_voltage_v": 14.8}):
        bad = dict(cfg)
        bad.update(bad_patch)
        p = tmp_path / "bad_4s.json"
        p.write_text(json.dumps(bad))
        with pytest.raises(ValueError):
            load_baro_v1_config(p)

    # Reject 4S voltage (16.8 V) and overvoltage (26.0 V); accept 22.0 V / 23.6 V
    timeouts = {"state": 2.0, "pose": 0.25, "velocity": 0.25, "estimator": 2.0, "battery": 4.0, "extended_state": 1.5}
    for v_bat, expect_ok in ((16.8, False), (21.5, False), (22.0, True), (23.6, True), (26.0, False)):
        reasons = check_physical_readiness(
            fcu_connected=True, armed=False, mode="MANUAL", identity=_ident(),
            expected_firmware="1.17.0", expected_autopilot=12, expected_vehicle_type=2,
            sample_ages=_ages(), timeouts=timeouts, estimator_flags=_flags(True),
            z_value=0.0, vz_value=0.0, battery_voltage_v=v_bat,
            min_battery_voltage_v=cfg["min_battery_voltage_v"],
            max_battery_voltage_v=cfg["max_battery_voltage_v"],
        )
        assert (reasons == []) is expect_ok


def test_post_flight_analyzer_summarizes_mission_and_hover_logs():
    sys.path.insert(0, str(ROOT / "scripts"))
    from analyze_v1_mission_log import analyze_log

    sitl_summary = analyze_log(ROOT / "logs" / "sitl_v1_mission_20261227_183028.json")
    assert sitl_summary["log_type"] == "v1_mission"
    assert sitl_summary["final_state"] == "COMPLETE"
    assert sitl_summary["hover_timer_s"] >= 10.0
    assert sitl_summary["command_transmission_enabled"] is False


def test_hover_characterization_excludes_transients_and_separates_px4_thrust():
    sys.path.insert(0, str(ROOT / "scripts"))
    from hover_characterization_logger import summarize_hover_samples

    samples = [
        # Ground disarmed (excluded)
        {"armed": False, "landed_state": 1, "ch3_norm": 0.0, "px4_target_thrust": 0.0, "vz_m_s": 0.0, "battery_voltage_v": 25.0, "battery_current_a": 0.5, "estimator_healthy": True, "telemetry_fresh": True},
        # Takeoff transient landed_state=3 (excluded)
        {"armed": True, "landed_state": 3, "ch3_norm": 0.60, "px4_target_thrust": 0.58, "vz_m_s": 0.10, "battery_voltage_v": 24.1, "battery_current_a": 22.0, "estimator_healthy": True, "telemetry_fresh": True},
        # High tilt transient (excluded)
        {"armed": True, "landed_state": 2, "ch3_norm": 0.55, "px4_target_thrust": 0.52, "vz_m_s": 0.05, "roll_deg": 15.0, "pitch_deg": 0.0, "battery_voltage_v": 24.0, "battery_current_a": 19.0, "estimator_healthy": True, "telemetry_fresh": True},
        # Stale telemetry (excluded)
        {"armed": True, "landed_state": 2, "ch3_norm": 0.55, "px4_target_thrust": 0.52, "vz_m_s": 0.02, "roll_deg": 1.0, "pitch_deg": 1.0, "battery_voltage_v": 24.0, "battery_current_a": 19.0, "estimator_healthy": True, "telemetry_fresh": False},
        # Unhealthy estimator (excluded)
        {"armed": True, "landed_state": 2, "ch3_norm": 0.55, "px4_target_thrust": 0.52, "vz_m_s": 0.02, "roll_deg": 1.0, "pitch_deg": 1.0, "battery_voltage_v": 24.0, "battery_current_a": 19.0, "estimator_healthy": False, "telemetry_fresh": True},
        # Two valid stable airborne hover samples (included)
        {"armed": True, "landed_state": 2, "ch3_norm": 0.42, "px4_target_thrust": 0.39, "vfr_hud_throttle": 0.41, "vz_m_s": 0.03, "roll_deg": 1.5, "pitch_deg": -1.0, "battery_voltage_v": 23.6, "battery_current_a": 16.0, "estimator_healthy": True, "telemetry_fresh": True},
        {"armed": True, "landed_state": 2, "ch3_norm": 0.44, "px4_target_thrust": 0.41, "vfr_hud_throttle": 0.43, "vz_m_s": -0.02, "roll_deg": -1.0, "pitch_deg": 1.0, "battery_voltage_v": 23.4, "battery_current_a": 17.0, "estimator_healthy": True, "telemetry_fresh": True},
    ]
    summary = summarize_hover_samples(samples)
    assert summary["airborne_sample_count"] == 5
    assert summary["hover_sample_count"] == 2
    assert summary["sufficient_evidence_for_hover_estimate"] is False
    assert summary["estimated_hover_rc_throttle_norm"] == 0.43
    assert summary["estimated_hover_px4_thrust"] == 0.4
    assert summary["estimated_hover_vfr_throttle"] == 0.42
    assert summary["hover_loaded_min_voltage_v"] == 23.4
    assert summary["hover_loaded_mean_current_a"] == 16.5
    assert summary["battery_voltage_in_6s_range"] is True
    assert summary["command_transmission_enabled"] is False


def test_hardware_dry_run_checks_complete_cancel_and_prevent_restart():
    sys.path.insert(0, str(ROOT / "scripts"))
    from autonomous_flight_v1_node import _run_dry_run_checks

    cfg = load_baro_v1_config(CFG_PATH)
    phys = {
        "identity": _ident(),
        "sample_ages": _ages(),
        "estimator_flags": _flags(True),
        "z_baro_m": 1.35,
        "battery_voltage_v": 23.5,
    }
    res = _run_dry_run_checks(cfg, phys)
    assert res["final_state"] == "COMPLETE"
    assert 0.8 <= res["max_rel_altitude_m"] <= 1.25
    assert res["hover_timer_s"] >= 10.0
    assert res["mission_completed"] is True
    assert res["restart_prevented"] is True
    assert res["cancellation_verified"] is True
    assert res["physical_commands_published"] == 0
    assert res["command_transmission_enabled"] is False
