import math

import pytest

from lift_config import units as u


@pytest.mark.parametrize(
    ("value", "unit", "table", "si"),
    [
        (1.0, "lb", u.MASS, 0.45359237),
        (16.0, "oz", u.MASS, 0.45359237),
        (1.0, "in", u.LENGTH, 0.0254),
        (1.0, "ft", u.LENGTH, 0.3048),
        (1.0, "lbf", u.FORCE, 4.4482216152605),
        (1.0, "kgf", u.FORCE, 9.80665),
        (1000.0, "mAh", u.CHARGE, 3600.0),
        (180.0, "deg", u.ANGLE, math.pi),
        (1.0, "lb_in2", u.INERTIA, 0.45359237 * 0.0254**2),
        (50.0, "pct", u.FRACTION, 0.5),
    ],
)
def test_conversion_to_si(value: float, unit: str, table: dict[str, float], si: float) -> None:
    assert u.to_si(value, unit, table) == pytest.approx(si, rel=1e-12)
    assert u.from_si(u.to_si(value, unit, table), unit, table) == pytest.approx(value)


def test_convert_quantities_vectors_and_nested() -> None:
    out = u.convert_quantities(
        {"position_in": [1, 2, 3], "inertia_lb_in2": [[1, 0], [0, 1]], "name": "x"},
        {"position": u.LENGTH, "inertia": u.INERTIA},
    )
    assert out["position"] == pytest.approx([0.0254, 0.0508, 0.0762])
    assert out["inertia"][0][0] == pytest.approx(0.45359237 * 0.0254**2)
    assert out["name"] == "x"


def test_missing_suffix_rejected() -> None:
    with pytest.raises(ValueError, match="explicit unit suffix"):
        u.convert_quantities({"mass": 3}, {"mass": u.MASS})


def test_unknown_unit_rejected() -> None:
    with pytest.raises(ValueError, match="unknown unit 'kgs'"):
        u.convert_quantities({"mass_kgs": 3}, {"mass": u.MASS})


def test_duplicate_units_rejected() -> None:
    with pytest.raises(ValueError, match="more than once"):
        u.convert_quantities({"mass_kg": 3, "mass_lb": 6}, {"mass": u.MASS})


def test_plain_fields_with_shared_prefix_allowed() -> None:
    out = u.convert_quantities(
        {"thrust_N": 1.0, "thrust_direction": [0, 0, -1]},
        {"thrust": u.FORCE},
        plain_fields={"thrust_direction"},
    )
    assert out["thrust_direction"] == [0, 0, -1]
