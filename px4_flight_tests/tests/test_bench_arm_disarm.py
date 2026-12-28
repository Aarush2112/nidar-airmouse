"""Automated tests for timed software arming/disarming bench-test supervisor."""

from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = ROOT / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from bench_arm_disarm_test import (  # noqa: E402
    BenchArmDisarmSupervisor,
    BenchArmInput,
    BenchArmState,
    run_sitl_bench_arm_disarm,
)


def test_timed_arm_hold_3s_and_auto_disarm():
    sup = BenchArmDisarmSupervisor(hold_seconds=3.0, request_timeout_s=5.0)
    st, cmd = sup.step(BenchArmInput(10.0, True, False, "MANUAL", 0.05))
    assert st == BenchArmState.ARM_REQUESTED and cmd == "ARM"

    # Still disarmed -> timer must NOT start
    st, cmd = sup.step(BenchArmInput(11.0, True, False, "MANUAL", 0.05))
    assert st == BenchArmState.ARM_REQUESTED and sup.arm_timer_started_s is None

    # Armed confirmed at t=11.5 -> timer starts now
    st, cmd = sup.step(BenchArmInput(11.5, True, True, "MANUAL", 0.05, arm_cmd_accepted=True))
    assert st == BenchArmState.ARMED_HOLD and sup.arm_timer_started_s == 11.5

    # Hold 2.9 s -> still armed
    st, cmd = sup.step(BenchArmInput(14.4, True, True, "MANUAL", 0.05))
    assert st == BenchArmState.ARMED_HOLD and cmd is None

    # Hold >= 3.0 s -> requests DISARM
    st, cmd = sup.step(BenchArmInput(14.55, True, True, "MANUAL", 0.05))
    assert st == BenchArmState.DISARM_REQUESTED and cmd == "DISARM"

    # Disarm confirmed -> COMPLETE
    st, cmd = sup.step(BenchArmInput(14.7, True, False, "MANUAL", 0.05, disarm_cmd_accepted=True))
    assert st == BenchArmState.COMPLETE and cmd is None


def test_rejection_timeout_and_comm_loss_abort():
    sup_rej = BenchArmDisarmSupervisor()
    sup_rej.step(BenchArmInput(1.0, True, False, "MANUAL", 0.05))
    st, _ = sup_rej.step(BenchArmInput(1.2, True, False, "MANUAL", 0.05, arm_cmd_accepted=False))
    assert st == BenchArmState.ABORT and sup_rej.abort_reason == "arming_rejected_by_fcu"

    sup_to = BenchArmDisarmSupervisor(request_timeout_s=2.0)
    sup_to.step(BenchArmInput(1.0, True, False, "MANUAL", 0.05))
    st, _ = sup_to.step(BenchArmInput(3.5, True, False, "MANUAL", 0.05))
    assert st == BenchArmState.ABORT and sup_to.abort_reason == "arming_timeout"

    sup_comm = BenchArmDisarmSupervisor()
    sup_comm.step(BenchArmInput(1.0, True, False, "MANUAL", 0.05))
    st, _ = sup_comm.step(BenchArmInput(1.2, False, False, "MANUAL", 0.05))
    assert st == BenchArmState.ABORT and sup_comm.abort_reason == "fcu_comm_loss_or_stale_state"


def test_refuses_non_sitl_domain(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    with pytest.raises(RuntimeError):
        run_sitl_bench_arm_disarm("/tmp")


def test_physical_bench_preflight_gates():
    sys.path.insert(0, str(ROOT / "src"))
    from autonomous_flight_v1 import load_baro_v1_config
    from physical_altitude_control import FcuIdentity, LANDED_STATE_ON_GROUND
    from physical_bench_arm_disarm import validate_physical_bench_preflight

    cfg = load_baro_v1_config(ROOT / "config" / "baro_altitude_hold_10s.json")
    ident = FcuIdentity("1.17.0", 12, 2, 1, 1)
    flags = {"attitude_status_flag": True, "pos_vert_abs_status_flag": True, "velocity_vert_status_flag": True}

    ok = validate_physical_bench_preflight(
        cfg, confirmed_props_off=True, ros_domain_id="0", fcu_connected=True,
        armed=False, mode="MANUAL", landed_state=LANDED_STATE_ON_GROUND,
        battery_voltage_v=23.4, estimator_flags=flags, identity=ident,
    )
    assert ok == []

    # Reject missing confirmation, SITL domain 76, non-MANUAL, 4S battery
    assert validate_physical_bench_preflight(
        cfg, confirmed_props_off=False, ros_domain_id="0", fcu_connected=True,
        armed=False, mode="MANUAL", landed_state=LANDED_STATE_ON_GROUND,
        battery_voltage_v=23.4, estimator_flags=flags, identity=ident,
    )
    assert validate_physical_bench_preflight(
        cfg, confirmed_props_off=True, ros_domain_id="76", fcu_connected=True,
        armed=False, mode="MANUAL", landed_state=LANDED_STATE_ON_GROUND,
        battery_voltage_v=23.4, estimator_flags=flags, identity=ident,
    )
    assert validate_physical_bench_preflight(
        cfg, confirmed_props_off=True, ros_domain_id="0", fcu_connected=True,
        armed=False, mode="OFFBOARD", landed_state=LANDED_STATE_ON_GROUND,
        battery_voltage_v=23.4, estimator_flags=flags, identity=ident,
    )
    assert validate_physical_bench_preflight(
        cfg, confirmed_props_off=True, ros_domain_id="0", fcu_connected=True,
        armed=False, mode="MANUAL", landed_state=LANDED_STATE_ON_GROUND,
        battery_voltage_v=16.5, estimator_flags=flags, identity=ident,
    )
