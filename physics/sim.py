"""The simulator: aircraft config + environment -> stepped 6-DOF state."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Final

import numpy as np

from lift_config.loader import LoadedAircraft
from lift_config.schema import Environment
from physics import rigidbody as rb
from physics.aero import (
    SurfaceActuator,
    WingAero,
    body_drag,
    turned_fraction,
    wash_dynamic_pressure,
)
from physics.battery import Battery
from physics.frames import Vec, cross, euler_from_quat, quat_to_dcm
from physics.ground import contact_force
from physics.mass import MassProps, aircraft_mass
from physics.motor import Motor

# Settling time before t = 0 so the aircraft starts at rest on its contacts (numerical).
_SETTLE_STEPS: Final = 1000


@dataclass(frozen=True)
class SimOutput:
    """Sensor-level view of the state, at the IMU location (what SITL receives)."""

    time: float
    position_ned: Vec
    velocity_ned: Vec
    quaternion: Vec
    euler: tuple[float, float, float]
    gyro_body: Vec
    accel_body: Vec
    airspeed: float
    battery_voltage: float
    battery_current: float
    state_of_charge: float
    payload_mass: float
    on_ground: bool
    motor_thrust: dict[str, float] = field(default_factory=dict)
    motor_throttle: dict[str, float] = field(default_factory=dict)
    motor_saturated: dict[str, bool] = field(default_factory=dict)
    motor_limit_exceeded: dict[str, bool] = field(default_factory=dict)
    surface_deflection: dict[str, float] = field(default_factory=dict)


@dataclass(frozen=True)
class _AeroWrench:
    force_body: Vec
    torque_body: Vec


class Simulator:
    """Steps the aircraft at a fixed timestep. Inputs are raw servo PWM values (us)."""

    def __init__(self, loaded: LoadedAircraft, env: Environment) -> None:
        self.config = loaded
        self.env = env
        ac = loaded.aircraft
        self.motors = [Motor(m, loaded.motor_models[m.model]) for m in ac.motors]
        self.surfaces = [SurfaceActuator(s) for s in ac.surfaces]
        self.wings = {w.id: WingAero(w) for w in ac.wings}
        self.battery = Battery(loaded.battery)
        self.gravity_ned = np.array([0.0, 0.0, env.gravity])
        self.wind_ned = np.array(env.wind_ned)
        self._imu = np.array(ac.imu_position)
        self._cda = np.array(ac.drag.cda)
        self._rot_damping = np.array(ac.drag.rotational_damping)
        self._contacts = [(c, np.array(c.position)) for c in ac.ground_contacts]
        self.reset()

    # ----------------------------------------------------------------- public API
    def reset(self) -> None:
        """Back to t = 0: full payload, full battery, at rest on the ground, level."""
        self.time = 0.0
        self.payload_released = False
        self.mass = aircraft_mass(self.config.aircraft.mass, self.config.aircraft.mass.payload.mass)
        self.battery.reset()
        for m in self.motors:
            m.reset()
            m.failed = False
        for s in self.surfaces:
            s.deflection = 0.0
        lowest = max(float((p - self.mass.cg)[2]) for _, p in self._contacts)
        self.x = rb.pack(
            np.array([0.0, 0.0, -lowest]), np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3)
        )
        self._last_accel = np.zeros(3)
        self._last_alpha = np.zeros(3)
        self._on_ground = True
        self._settle()

    def step(self, pwm: list[int] | tuple[int, ...], duration: float) -> SimOutput:
        """Advance by ``duration`` seconds holding ``pwm`` (index 0 = servo channel 1).

        ``duration`` is split into equal sub-steps no longer than the environment timestep.
        """
        n = max(1, math.ceil(duration / self.env.timestep - 1e-9))
        h = duration / n
        for _ in range(n):
            self._substep(pwm, h)
        return self.output()

    def set_payload_mass(self, payload_mass: float) -> None:
        """Change payload mid-flight. Position and velocity of the airframe stay continuous."""
        old_cg = self.mass.cg
        self.mass = aircraft_mass(self.config.aircraft.mass, payload_mass)
        p, v, q, omega = rb.unpack(self.x)
        dcm = quat_to_dcm(q)
        shift = self.mass.cg - old_cg
        self.x = rb.pack(p + dcm @ shift, v + dcm @ cross(omega, shift), q, omega)

    def release_payload(self) -> None:
        self.payload_released = True
        self.set_payload_mass(0.0)

    def set_wind(self, wind_ned: Vec | tuple[float, float, float]) -> None:
        self.wind_ned = np.array(wind_ned, dtype=float)

    def fail_motor(self, motor_id: str, failed: bool = True) -> None:
        for m in self.motors:
            if m.id == motor_id:
                m.failed = failed
                return
        raise KeyError(f"no motor '{motor_id}'")

    def set_state(
        self,
        position_ned: Vec | None = None,
        velocity_ned: Vec | None = None,
        quaternion: Vec | None = None,
        omega_body: Vec | None = None,
    ) -> None:
        """Override parts of the CG state (tests and scenario set-up)."""
        p, v, q, w = (a.copy() for a in rb.unpack(self.x))
        self.x = rb.pack(
            p if position_ned is None else np.asarray(position_ned, dtype=float),
            v if velocity_ned is None else np.asarray(velocity_ned, dtype=float),
            q if quaternion is None else np.asarray(quaternion, dtype=float),
            w if omega_body is None else np.asarray(omega_body, dtype=float),
        )

    @property
    def cg_state(self) -> tuple[Vec, Vec, Vec, Vec]:
        return rb.unpack(self.x)

    def output(self) -> SimOutput:
        p, v, q, omega = rb.unpack(self.x)
        dcm = quat_to_dcm(q)
        r = self._imu - self.mass.cg
        pos = p + dcm @ r
        vel = v + dcm @ cross(omega, r)
        f_cg_body = dcm.T @ (self._last_accel - self.gravity_ned)
        accel = f_cg_body + cross(self._last_alpha, r) + cross(omega, cross(omega, r))
        v_air_body = dcm.T @ (vel - self.wind_ned)
        return SimOutput(
            time=self.time,
            position_ned=pos,
            velocity_ned=vel,
            quaternion=q.copy(),
            euler=euler_from_quat(q),
            gyro_body=omega.copy(),
            accel_body=accel,
            airspeed=max(float(v_air_body[0]), 0.0),
            battery_voltage=self.battery.voltage,
            battery_current=self.battery.current,
            state_of_charge=self.battery.state_of_charge,
            payload_mass=self.mass.mass - self.config.aircraft.mass.empty,
            on_ground=self._on_ground,
            motor_thrust={m.id: m.thrust for m in self.motors},
            motor_throttle={m.id: m.throttle for m in self.motors},
            motor_saturated={m.id: m.saturated for m in self.motors},
            motor_limit_exceeded={m.id: m.limit_exceeded for m in self.motors},
            surface_deflection={s.id: s.deflection for s in self.surfaces},
        )

    # ---------------------------------------------------------------- internals
    def _settle(self) -> None:
        zeros: tuple[int, ...] = ()
        for _ in range(_SETTLE_STEPS):
            self._substep(zeros, self.env.timestep)
        p, _, q, _ = rb.unpack(self.x)
        self.x = rb.pack(p.copy(), np.zeros(3), q.copy(), np.zeros(3))
        self.time = 0.0
        self.battery.reset()

    @staticmethod
    def _pwm(pwm: list[int] | tuple[int, ...], channel: int) -> float:
        return float(pwm[channel - 1]) if channel <= len(pwm) else 0.0

    def _substep(self, pwm: list[int] | tuple[int, ...], h: float) -> None:
        release = self.config.aircraft.payload_release
        if (
            release is not None
            and not self.payload_released
            and self._pwm(pwm, release.servo_channel) > release.release_above
        ):
            self.release_payload()

        voltage = self.battery.voltage
        for m in self.motors:
            m.update(self._pwm(pwm, m.instance.servo_channel), voltage, h)
        for s in self.surfaces:
            s.update(self._pwm(pwm, s.surface.servo_channel), h)
        total_current = sum(m.current for m in self.motors)
        self.battery.step(total_current + self.config.aircraft.avionics_current, h)

        aero = self._aero_wrench(self.x)
        mass: MassProps = self.mass

        def wrench(x: Vec, dcm: Vec) -> rb.Wrench:
            return self._wrench(x, dcm, aero)

        def f(x: Vec) -> Vec:
            return rb.derivative(
                x, wrench, mass.mass, mass.inertia, mass.inertia_inv, self.gravity_ned
            )

        self.x = rb.rk4_step(self.x, h, f)
        self.time += h
        dcm = quat_to_dcm(self.x[6:10])
        self._last_accel, self._last_alpha = rb.accelerations(
            self.x,
            wrench(self.x, dcm),
            mass.mass,
            mass.inertia,
            mass.inertia_inv,
            self.gravity_ned,
        )

    def _wrench(self, x: Vec, dcm: Vec, aero: _AeroWrench) -> rb.Wrench:
        """Total non-gravity force (world) and torque about the CG (body)."""
        p, v, _, omega = rb.unpack(x)
        force_world = dcm @ aero.force_body
        torque_body = aero.torque_body - self._rot_damping * omega
        on_ground = False
        for contact, pos in self._contacts:
            c = contact_force(
                contact,
                pos - self.mass.cg,
                p,
                v,
                dcm,
                omega,
                self.env.friction_regularisation_speed,
            )
            if c is not None:
                on_ground = True
                force_world = force_world + c.force_world
                torque_body = torque_body + dcm.T @ cross(c.point_world, c.force_world)
        self._on_ground = on_ground
        return force_world, torque_body

    def _aero_wrench(self, x: Vec) -> _AeroWrench:
        """Propulsion + aerodynamic forces, body frame, held constant over one sub-step."""
        _, v, q, omega = rb.unpack(x)
        dcm = quat_to_dcm(q)
        rho = self.env.air_density
        cg = self.mass.cg
        v_air = dcm.T @ (v - self.wind_ned)
        q_inf = 0.5 * rho * float(v_air @ v_air)
        force = np.zeros(3)
        torque = np.zeros(3)

        def apply(f: Vec, at: Vec) -> None:
            nonlocal force, torque
            force = force + f
            torque = torque + cross(at - cg, f)

        q_wash: dict[str, float] = {}
        for m in self.motors:
            qw = wash_dynamic_pressure(m.thrust, m.disk_area, rho, float(v_air @ m.direction))
            q_wash[m.id] = qw
            torque = torque + m.reaction_torque()
            wing_id = m.instance.wash_wing
            if wing_id is None:
                apply(m.force(), m.position)
                continue
            wing = self.wings[wing_id].wing
            s = turned_fraction(qw, q_inf)
            apply((1.0 - s) * m.force(), m.position)
            apply(
                s * wing.wing_lift_factor * m.thrust * np.array(wing.hover_force_direction),
                np.array(wing.position),
            )

        for wa in self.wings.values():
            at = np.array(wa.wing.position)
            apply(wa.force(v_air + cross(omega, at - cg), rho), at)

        for sa in self.surfaces:
            at = np.array(sa.surface.position)
            v_local = v_air + cross(omega, at - cg)
            q_local = 0.5 * rho * float(v_local @ v_local)
            q_local += sum(q_wash[mid] for mid in sa.surface.wash_motors)
            apply(sa.force(q_local), at)

        force = force + body_drag(v_air, self._cda, rho)
        return _AeroWrench(force, torque)
