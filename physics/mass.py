"""Mass properties of the aircraft with a (changeable) payload."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from functools import cached_property

import numpy as np

from lift_config.schema import MassProperties
from physics.frames import Vec


@dataclass(frozen=True)
class MassProps:
    mass: float
    cg: Vec  # body frame, from the yaml datum
    inertia: Vec  # 3x3, about cg, body axes

    @cached_property
    def inertia_inv(self) -> Vec:
        return np.linalg.inv(self.inertia)


@dataclass(frozen=True)
class MassPart:
    mass: float
    cg: Vec
    inertia: Vec  # about the part's own CG


def combine(parts: Sequence[MassPart]) -> MassProps:
    """Total mass, CG and inertia about the total CG (parallel-axis theorem)."""
    total = sum(p.mass for p in parts)
    if total <= 0:
        raise ValueError("total mass must be positive")
    cg = sum((p.mass * p.cg for p in parts), np.zeros(3)) / total
    inertia = np.zeros((3, 3))
    for p in parts:
        r = p.cg - cg
        inertia += p.inertia + p.mass * (float(r @ r) * np.eye(3) - np.outer(r, r))
    return MassProps(total, cg, inertia)


def aircraft_mass(props: MassProperties, payload_mass: float) -> MassProps:
    """Empty aircraft plus a payload of ``payload_mass`` kg at the yaml payload CG.

    The payload inertia (if given) is scaled with its mass; without it the payload is a
    point mass.
    """
    if payload_mass < 0:
        raise ValueError("payload mass must be non-negative")
    parts = [MassPart(props.empty, np.array(props.empty_cg), np.array(props.empty_inertia))]
    if payload_mass > 0:
        nominal = props.payload
        inertia = np.zeros((3, 3))
        if nominal.inertia is not None and nominal.mass > 0:
            inertia = np.array(nominal.inertia) * (payload_mass / nominal.mass)
        parts.append(MassPart(payload_mass, np.array(nominal.cg), inertia))
    return combine(parts)
