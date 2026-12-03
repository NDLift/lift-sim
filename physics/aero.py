"""Aerodynamics: prop-wash turning by the wings, wing lift/drag, control surfaces, drag.

Prop wash (momentum theory). A prop producing thrust T with disk area A and axial inflow
V has induced velocity v_i = (-V + sqrt(V^2 + 2T/(rho A))) / 2. Its fully developed
slipstream moves at V + 2 v_i, so the extra dynamic pressure it adds over the freestream is
q_wash = 1/2 rho ((V + 2 v_i)^2 - V^2), which equals T/A in hover.

Wing turning of the wash (deflected slipstream). For a motor whose wash hits a wing, a
fraction s = q_wash / (q_wash + q_inf) of its thrust is treated as turned by the wing:
that part becomes eta*T along the wing's hover_force_direction, applied at the wing; the
rest stays as raw thrust along the motor axis at the hub. In hover s = 1, so the wing
delivers exactly eta*T (eta = wing_lift_factor <= 1): the wing never adds force beyond
the thrust. As airspeed grows s -> 0 and the wing flies on freestream lift instead.

Wing freestream lift: linear CL(alpha) up to +-cl_max, flat plate beyond stall
(CL = cd_90 sin a cos a, CD = cd0 + cd_90 sin^2 a); induced drag CL^2/(pi e AR).
The wash's own contribution to wing lift in forward flight is ignored (conservative).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from lift_config.schema import Surface, Wing
from physics.frames import Vec


def wash_dynamic_pressure(thrust: float, disk_area: float, rho: float, v_axial: float) -> float:
    """Extra dynamic pressure in the fully developed slipstream (Pa)."""
    if thrust <= 0:
        return 0.0
    v = max(v_axial, 0.0)
    v_i = 0.5 * (-v + math.sqrt(v * v + 2.0 * thrust / (rho * disk_area)))
    return 0.5 * rho * ((v + 2.0 * v_i) ** 2 - v * v)


def turned_fraction(q_wash: float, q_inf: float) -> float:
    """Share of a motor's thrust turned by its wing (1 in hover, -> 0 at speed)."""
    total = q_wash + q_inf
    return q_wash / total if total > 0 else 0.0


@dataclass(frozen=True)
class WingAero:
    wing: Wing

    @property
    def aspect_ratio(self) -> float:
        return self.wing.span**2 / self.wing.area

    def coefficients(self, alpha: float) -> tuple[float, float]:
        """(CL, CD) at angle of attack alpha (rad, any value in [-pi, pi])."""
        w = self.wing
        a_pos = (w.cl_max - w.cl0) / w.cl_alpha
        a_neg = (-w.cl_max - w.cl0) / w.cl_alpha
        if a_neg <= alpha <= a_pos:
            cl = w.cl0 + w.cl_alpha * alpha
            cd = w.cd0 + cl * cl / (math.pi * w.oswald_efficiency * self.aspect_ratio)
        else:
            cl = w.cd_90 * math.sin(alpha) * math.cos(alpha)
            cd = w.cd0 + w.cd_90 * math.sin(alpha) ** 2
        return cl, cd

    def force(self, v_air_body: Vec, rho: float) -> Vec:
        """Freestream lift + drag (body frame) for the air-relative velocity at the wing.

        v_air_body is the aircraft's velocity relative to the air, in body axes. Only the
        x-z (chordwise) component matters for this 2-D model.
        """
        u, w = float(v_air_body[0]), float(v_air_body[2])
        speed2 = u * u + w * w
        if speed2 < 1e-12:
            return np.zeros(3)
        speed = math.sqrt(speed2)
        alpha = math.atan2(w, u) + self.wing.incidence
        cl, cd = self.coefficients(alpha)
        q_s = 0.5 * rho * speed2 * self.wing.area
        drag_dir = -np.array([u, 0.0, w]) / speed
        lift_dir = np.array([w, 0.0, -u]) / speed
        return q_s * (cl * lift_dir + cd * drag_dir)


@dataclass
class SurfaceActuator:
    """A control surface: PWM -> deflection (rate limited) -> force."""

    surface: Surface
    deflection: float = 0.0

    @property
    def id(self) -> str:
        return self.surface.id

    def target(self, pwm: float) -> float:
        s = self.surface
        if pwm <= 0:  # channel not driven by SITL
            return 0.0
        if pwm >= s.pwm_trim:
            frac = min((pwm - s.pwm_trim) / (s.pwm_max - s.pwm_trim), 1.0)
        else:
            frac = -min((s.pwm_trim - pwm) / (s.pwm_trim - s.pwm_min), 1.0)
        if s.reversed:
            frac = -frac
        return frac * (s.deflection_max if frac >= 0 else -s.deflection_min)

    def update(self, pwm: float, dt: float) -> None:
        step = self.surface.max_rate * dt
        delta = self.target(pwm) - self.deflection
        self.deflection += max(-step, min(step, delta))

    def force(self, q_local: float) -> Vec:
        s = self.surface
        return s.cl_delta * self.deflection * s.area * q_local * np.array(s.force_direction)


def body_drag(v_air_body: Vec, cda: Vec, rho: float) -> Vec:
    """Per-axis quadratic drag, body frame, applied at the CG."""
    speed = float(np.linalg.norm(v_air_body))
    return -0.5 * rho * speed * cda * v_air_body
