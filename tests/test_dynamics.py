from pathlib import Path
from typing import Any

import numpy as np
import pytest

from physics import rigidbody as rb
from physics.aero import wash_dynamic_pressure
from physics.frames import quat_from_euler
from physics.mass import MassPart, aircraft_mass, combine
from tests.conftest import AircraftWriter
from tests.physics_helpers import make_sim, tilted_wing_variant

G = 10.0  # tests/fixtures/environment/test.yaml
NO_PWM = [0] * 16


def _airborne(sim: Any, altitude: float = 100.0) -> None:
    sim.set_state(position_ned=np.array([0.0, 0.0, -altitude]), velocity_ned=np.zeros(3))


def test_at_rest_on_ground(data_root: Path) -> None:
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)
    out = sim.step(NO_PWM, 0.5)
    assert out.on_ground
    assert out.accel_body == pytest.approx([0, 0, -G], abs=1e-3)
    assert out.velocity_ned == pytest.approx([0, 0, 0], abs=1e-4)
    assert out.gyro_body == pytest.approx([0, 0, 0], abs=1e-6)


def test_free_fall(data_root: Path) -> None:
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)
    _airborne(sim)
    out = sim.step(NO_PWM, 1.0)
    assert out.velocity_ned == pytest.approx([0, 0, G * 1.0], rel=1e-9)
    assert out.position_ned[2] == pytest.approx(-100.0 + 0.5 * G, rel=1e-9)
    assert out.accel_body == pytest.approx([0, 0, 0], abs=1e-9)


def _hold_throttle(sim: Any, throttle: float) -> None:
    for m in sim.motors:
        m.throttle = throttle


def test_hover_equilibrium_vertical_motors(data_root: Path) -> None:
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)
    _airborne(sim)
    # weight 20 N over 4 motors = 5 N each = throttle 0.125 at 20 V (40 N full scale)
    _hold_throttle(sim, 0.125)
    out = sim.step([1125] * 4, 1.0)
    assert out.velocity_ned == pytest.approx([0, 0, 0], abs=1e-9)
    assert out.accel_body == pytest.approx([0, 0, -G], abs=1e-9)
    assert out.gyro_body == pytest.approx([0, 0, 0], abs=1e-12)


def test_hover_equilibrium_with_wing_turning(
    make_aircraft: AircraftWriter, data_root: Path
) -> None:
    """Thrust = weight / eta per motor holds a hover; no horizontal force from 45 deg tilt."""
    eta = 0.8
    sim = make_sim(make_aircraft(tilted_wing_variant(eta)), data_root)
    _airborne(sim)
    throttle = (20.0 / 4 / eta) / 40.0
    _hold_throttle(sim, throttle)
    out = sim.step([1000 + 1000 * throttle] * 4, 1.0)
    assert out.velocity_ned == pytest.approx([0, 0, 0], abs=1e-9)
    assert out.accel_body == pytest.approx([0, 0, -G], abs=1e-9)


def test_wing_never_exceeds_thrust_in_hover(make_aircraft: AircraftWriter, data_root: Path) -> None:
    eta = 0.9
    sim = make_sim(make_aircraft(tilted_wing_variant(eta)), data_root)
    _airborne(sim)
    for m in sim.motors:
        m.thrust = 7.0
    aero = sim._aero_wrench(sim.x)
    total_thrust = 4 * 7.0
    assert aero.force_body == pytest.approx([0, 0, -eta * total_thrust])
    assert np.linalg.norm(aero.force_body) <= total_thrust


def test_turned_share_falls_with_airspeed(make_aircraft: AircraftWriter, data_root: Path) -> None:
    sim = make_sim(make_aircraft(tilted_wing_variant(0.9)), data_root)
    _airborne(sim)
    for m in sim.motors:
        m.thrust = 7.0
    hover = sim._aero_wrench(sim.x).force_body
    sim.set_state(velocity_ned=np.array([20.0, 0, 0]))
    cruise = sim._aero_wrench(sim.x).force_body
    assert hover[0] == pytest.approx(0.0, abs=1e-12)
    assert cruise[0] > hover[0]  # raw forward thrust component reappears (net of drag)


def test_wash_dynamic_pressure_hover_is_thrust_over_area() -> None:
    assert wash_dynamic_pressure(100.0, 0.5, 1.2, 0.0) == pytest.approx(200.0)
    assert wash_dynamic_pressure(0.0, 0.5, 1.2, 10.0) == 0.0


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_pure_torque_gives_inverse_inertia(axis: int) -> None:
    inertia = np.array([[0.2, 0.01, -0.02], [0.01, 0.3, 0.0], [-0.02, 0.0, 0.4]])
    torque = np.zeros(3)
    torque[axis] = 1.5
    x = rb.pack(np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3))
    _, alpha = rb.accelerations(
        x, (np.zeros(3), torque), 2.0, inertia, np.linalg.inv(inertia), np.zeros(3)
    )
    assert alpha == pytest.approx(np.linalg.solve(inertia, torque))

    def f(xv: np.ndarray) -> np.ndarray:
        return rb.derivative(
            xv,
            lambda _x, _d: (np.zeros(3), torque),
            2.0,
            inertia,
            np.linalg.inv(inertia),
            np.zeros(3),
        )

    # From rest, omega = alpha * t to first order; the gyroscopic term omega x (I omega)
    # adds an O(t^2) error once omega builds up, so check over a single 1 ms step.
    x = rb.rk4_step(x, 0.001, f)
    assert x[10:13] == pytest.approx(np.linalg.solve(inertia, torque) * 0.001, rel=1e-3)


def test_torque_free_rotation_conserves_energy_and_momentum() -> None:
    inertia = np.diag([0.2, 0.3, 0.4])
    inv = np.linalg.inv(inertia)
    x = rb.pack(np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]), np.array([1.0, 2.0, 0.5]))

    def f(xv: np.ndarray) -> np.ndarray:
        return rb.derivative(
            xv, lambda _x, _d: (np.zeros(3), np.zeros(3)), 1.0, inertia, inv, np.zeros(3)
        )

    from physics.frames import quat_to_dcm

    def invariants(xv: np.ndarray) -> tuple[float, np.ndarray]:
        w = xv[10:13]
        return 0.5 * w @ inertia @ w, quat_to_dcm(xv[6:10]) @ (inertia @ w)

    e0, h0 = invariants(x)
    for _ in range(2000):
        x = rb.rk4_step(x, 0.001, f)
    e1, h1 = invariants(x)
    assert e1 == pytest.approx(e0, rel=1e-8)
    assert h1 == pytest.approx(h0, rel=1e-6)


def test_gyro_is_body_frame(data_root: Path) -> None:
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)
    _airborne(sim)
    sim.set_state(quaternion=quat_from_euler(0, 0, np.pi / 2), omega_body=np.array([0.1, 0, 0]))
    out = sim.step(NO_PWM, 0.1)
    assert out.gyro_body == pytest.approx([0.1, 0, 0])
    roll, pitch, yaw = out.euler
    assert roll == pytest.approx(0.01, rel=1e-6)
    assert pitch == pytest.approx(0.0, abs=1e-12)
    assert yaw == pytest.approx(np.pi / 2)


def test_imu_offset_sees_centripetal(make_aircraft: AircraftWriter, data_root: Path) -> None:
    def offset(d: dict[str, Any]) -> None:
        d["imu_position_m"] = [0.1, 0.0, 0.0]

    sim = make_sim(make_aircraft(offset), data_root)
    _airborne(sim)
    sim.set_state(omega_body=np.array([0, 0, 2.0]))
    out = sim.step(NO_PWM, 0.001)
    assert out.accel_body == pytest.approx([-(2.0**2) * 0.1, 0, 0], abs=1e-6)


def test_parallel_axis_combination() -> None:
    a = MassPart(1.0, np.array([1.0, 0, 0]), np.zeros((3, 3)))
    b = MassPart(1.0, np.array([-1.0, 0, 0]), np.zeros((3, 3)))
    props = combine([a, b])
    assert props.mass == 2.0
    assert props.cg == pytest.approx([0, 0, 0])
    assert np.diag(props.inertia) == pytest.approx([0, 2, 2])


def test_payload_change_moves_cg(make_aircraft: AircraftWriter, data_root: Path) -> None:
    def payload(d: dict[str, Any]) -> None:
        d["mass"]["payload"] = {"mass_kg": 2.0, "cg_m": [0, 0, 0.2]}

    sim = make_sim(make_aircraft(payload), data_root)
    assert sim.mass.mass == pytest.approx(4.0)
    assert sim.mass.cg == pytest.approx([0, 0, 0.1])
    _airborne(sim)
    datum_before = sim.cg_state[0] - sim.mass.cg
    sim.release_payload()
    assert sim.mass.mass == pytest.approx(2.0)
    assert sim.mass.cg == pytest.approx([0, 0, 0])
    assert sim.cg_state[0] - sim.mass.cg == pytest.approx(datum_before)
    full = aircraft_mass(sim.config.aircraft.mass, 2.0)
    assert full.inertia[0, 0] > sim.mass.inertia[0, 0]


def test_payload_release_from_servo(make_aircraft: AircraftWriter, data_root: Path) -> None:
    def release(d: dict[str, Any]) -> None:
        d["mass"]["payload"] = {"mass_kg": 1.0, "cg_m": [0, 0, 0.1]}
        d["payload_release"] = {
            "servo_channel": 9,
            "release_above_us": 1700,
            "pwm_min_us": 1000,
            "pwm_max_us": 2000,
            "ap_function": 28,
        }

    sim = make_sim(make_aircraft(release), data_root)
    pwm = [0] * 16
    pwm[8] = 1500
    assert sim.step(pwm, 0.01).payload_mass == pytest.approx(1.0)
    pwm[8] = 1900
    assert sim.step(pwm, 0.01).payload_mass == pytest.approx(0.0)


def test_substeps_never_exceed_timestep(data_root: Path) -> None:
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)
    out = sim.step(NO_PWM, 1 / 400)
    assert out.time == pytest.approx(1 / 400)
