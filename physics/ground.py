"""Ground contact: spring-damper normal force and regularised Coulomb friction per point.

The ground is the plane z = 0 of the NED world frame (z > 0 is below ground).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from lift_config.schema import GroundContact
from physics.frames import Vec, cross


@dataclass(frozen=True)
class ContactForce:
    force_world: Vec
    point_world: Vec  # relative to the CG, world axes


def contact_force(
    contact: GroundContact,
    r_body: Vec,
    pos_cg: Vec,
    vel_cg: Vec,
    dcm: Vec,
    omega_body: Vec,
    reg_speed: float,
) -> ContactForce | None:
    """Force from one contact point at body offset ``r_body`` from the CG, or None."""
    r_world = dcm @ r_body
    p = pos_cg + r_world
    depth = float(p[2])
    if depth <= 0.0:
        return None
    v = vel_cg + dcm @ cross(omega_body, r_body)
    normal = contact.stiffness * depth + contact.damping * float(v[2])
    if normal <= 0.0:
        return None
    v_t = np.array([v[0], v[1], 0.0])
    slip = float(np.linalg.norm(v_t))
    friction = -contact.friction * normal * v_t / max(slip, reg_speed)
    return ContactForce(friction + np.array([0.0, 0.0, -normal]), r_world)
