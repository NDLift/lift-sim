import math

import pytest

from lift_config.schema import Surface
from physics.aero import SurfaceActuator

BASE = {
    "id": "s",
    "position_m": [0, 0, 0],
    "hinge_axis": [0, 1, 0],
    "force_direction": [0, 0, -1],
    "area_m2": 0.01,
    "cl_delta_per_rad": 2.0,
    "deflection_min_deg": -20,
    "deflection_max_deg": 30,
    "max_rate_deg_per_s": 100,
    "in_prop_wash": False,
    "servo_channel": 1,
    "pwm_min_us": 1000,
    "pwm_max_us": 2000,
    "pwm_trim_us": 1500,
    "ap_function": 4,
}


def _surface(**kw: object) -> SurfaceActuator:
    return SurfaceActuator(Surface.model_validate({**BASE, **kw}))


def test_pwm_maps_to_deflection_limits() -> None:
    s = _surface()
    assert s.target(1500) == 0.0
    assert s.target(2000) == pytest.approx(math.radians(30))
    assert s.target(1000) == pytest.approx(math.radians(-20))
    assert s.target(1750) == pytest.approx(math.radians(15))


def test_reversed() -> None:
    assert _surface(reversed=True).target(2000) == pytest.approx(math.radians(-20))


def test_rate_limit() -> None:
    s = _surface()
    s.update(2000, 0.1)
    assert s.deflection == pytest.approx(math.radians(10))


def test_force_scales_with_dynamic_pressure() -> None:
    s = _surface()
    s.deflection = 0.1
    assert s.force(100.0) == pytest.approx([0, 0, -2.0 * 0.1 * 0.01 * 100.0])
