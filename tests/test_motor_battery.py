import math
from pathlib import Path

import numpy as np
import pytest

from lift_config.loader import load_battery, load_motor
from lift_config.schema import MotorInstance
from physics.battery import Battery
from physics.motor import Motor, MotorPerformance


@pytest.fixture
def perf(data_root: Path) -> MotorPerformance:
    return MotorPerformance(load_motor(data_root / "motors" / "test-linear.yaml"))


def test_exact_at_table_nodes(perf: MotorPerformance) -> None:
    assert perf.at(0.5, 20.0) == pytest.approx((20.0, 10.0))
    assert perf.at(1.0, 30.0) == pytest.approx((60.0, 30.0))


def test_linear_between_throttle_points(perf: MotorPerformance) -> None:
    assert perf.at(0.25, 20.0) == pytest.approx((10.0, 5.0))


def test_linear_between_voltages(perf: MotorPerformance) -> None:
    assert perf.at(1.0, 25.0) == pytest.approx((50.0, 25.0))


def test_clamped_in_throttle(perf: MotorPerformance) -> None:
    assert perf.at(1.5, 20.0) == pytest.approx((40.0, 20.0))
    assert perf.at(-0.2, 20.0) == pytest.approx((0.0, 0.0))


def test_voltage_scaling_outside_tables(perf: MotorPerformance) -> None:
    assert perf.at(1.0, 10.0)[0] == pytest.approx(40.0 * (10 / 20) ** 2)
    assert perf.at(1.0, 40.0)[0] == pytest.approx(60.0 * (40 / 30) ** 2)


def _motor(data_root: Path, spin: str) -> Motor:
    inst = MotorInstance.model_validate(
        {
            "id": "m",
            "model": "test-linear",
            "position_m": [0, 0, 0],
            "thrust_direction": [0, 0, -1],
            "spin": spin,
            "servo_channel": 1,
            "pwm_min_us": 1000,
            "pwm_max_us": 2000,
            "ap_function": 33,
        }
    )
    return Motor(inst, load_motor(data_root / "motors" / "test-linear.yaml"))


def test_pwm_to_throttle_and_lag(data_root: Path) -> None:
    m = _motor(data_root, "ccw")
    assert m.throttle_command(1500) == 0.5
    assert m.throttle_command(900) == 0.0
    assert m.throttle_command(0) == 0.0
    m.update(2000, 20.0, 0.02)  # one time constant
    assert m.throttle == pytest.approx(1 - math.exp(-1))
    assert m.saturated
    for _ in range(500):
        m.update(2000, 20.0, 0.001)
    assert m.thrust == pytest.approx(40.0, rel=1e-6)


@pytest.mark.parametrize(("spin", "yaw_sign"), [("ccw", 1.0), ("cw", -1.0)])
def test_reaction_torque_sign(data_root: Path, spin: str, yaw_sign: float) -> None:
    """A ccw prop (seen from above, thrust up) yaws the body nose-right (+z in FRD)."""
    m = _motor(data_root, spin)
    m.thrust = 10.0
    assert m.reaction_torque() == pytest.approx([0, 0, yaw_sign * 0.02 * 10.0])


def test_time_limit_flagged_not_enforced(data_root: Path) -> None:
    m = _motor(data_root, "cw")
    m.throttle = 1.0
    for _ in range(600):
        m.update(2000, 20.0, 0.001)
    assert m.limit_exceeded
    assert m.thrust == pytest.approx(40.0)


def test_failed_motor_spins_down(data_root: Path) -> None:
    m = _motor(data_root, "cw")
    m.throttle = 1.0
    m.failed = True
    for _ in range(500):
        m.update(2000, 20.0, 0.001)
    assert m.thrust < 0.01


def test_battery_sag_and_drain(data_root: Path) -> None:
    b = Battery(load_battery(data_root / "batteries" / "test-sag.yaml"))
    assert b.voltage == pytest.approx(20.0)
    b.step(10.0, 0.0)
    assert b.voltage == pytest.approx(20.0 - 10.0 * 0.1)
    b.step(10.0, 36.0)  # 0.1 Ah of 1 Ah
    assert b.state_of_charge == pytest.approx(0.9)
    assert b.voltage == pytest.approx(5 * 3.9 - 1.0)
    assert b.consumed_mAh == pytest.approx(100.0)


def test_sag_reduces_available_thrust(perf: MotorPerformance) -> None:
    assert perf.max_thrust(15.0) < perf.max_thrust(20.0)
    assert perf.max_thrust(15.0) == pytest.approx(40.0 * (15 / 20) ** 2)


def test_battery_curve_interpolated(data_root: Path) -> None:
    b = Battery(load_battery(data_root / "batteries" / "test-sag.yaml"))
    assert b.open_circuit_voltage(0.5) == pytest.approx(5 * 3.5)
    assert np.isclose(b.open_circuit_voltage(0.0), 15.0)
