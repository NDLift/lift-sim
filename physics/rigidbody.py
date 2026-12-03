"""6-DOF rigid-body equations of motion and a fixed-step RK4 integrator.

State vector x (13): [p_ned(3), v_ned(3), q(4) body->NED, omega_body(3)], all for the CG.
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np

from physics.frames import Vec, cross, quat_derivative, quat_to_dcm

# (force in world frame excluding gravity, torque about the CG in body frame)
Wrench = tuple[Vec, Vec]
WrenchFn = Callable[[Vec, Vec], Wrench]  # (x, dcm) -> wrench


def pack(position: Vec, velocity: Vec, quaternion: Vec, omega: Vec) -> Vec:
    return np.concatenate([position, velocity, quaternion, omega])


def unpack(x: Vec) -> tuple[Vec, Vec, Vec, Vec]:
    return x[0:3], x[3:6], x[6:10], x[10:13]


def accelerations(
    x: Vec,
    wrench: Wrench,
    mass: float,
    inertia: Vec,
    inertia_inv: Vec,
    gravity_ned: Vec,
) -> tuple[Vec, Vec]:
    """Linear acceleration (world) and angular acceleration (body) from a wrench."""
    force_world, torque_body = wrench
    omega = x[10:13]
    accel = force_world / mass + gravity_ned
    alpha = inertia_inv @ (torque_body - cross(omega, inertia @ omega))
    return accel, alpha


def derivative(
    x: Vec,
    wrench_fn: WrenchFn,
    mass: float,
    inertia: Vec,
    inertia_inv: Vec,
    gravity_ned: Vec,
) -> Vec:
    _, v, q, omega = unpack(x)
    dcm = quat_to_dcm(q / np.linalg.norm(q))
    accel, alpha = accelerations(x, wrench_fn(x, dcm), mass, inertia, inertia_inv, gravity_ned)
    return np.concatenate([v, accel, quat_derivative(q, omega), alpha])


def rk4_step(x: Vec, dt: float, f: Callable[[Vec], Vec]) -> Vec:
    k1 = f(x)
    k2 = f(x + 0.5 * dt * k1)
    k3 = f(x + 0.5 * dt * k2)
    k4 = f(x + dt * k3)
    out = x + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
    out[6:10] /= np.linalg.norm(out[6:10])
    return out
