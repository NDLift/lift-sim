"""Unit-suffix handling for yaml keys.

Yaml keys that carry a physical quantity must end with an explicit unit suffix, e.g.
``mass_lb: 15`` or ``position_in: [12, 0, -3]``. On load the suffix is stripped and the
value converted to SI, so the schema field ``mass`` is always in kg.

The conversion factors here are unit *definitions* (exact or standard values), not data
about any aircraft.
"""

from __future__ import annotations

import math
from collections.abc import Collection, Mapping
from typing import Any

# Exact definitions: 1 in = 0.0254 m, 1 lb = 0.45359237 kg, standard gravity 9.80665 m/s^2.
_INCH = 0.0254
_FOOT = 0.3048
_POUND = 0.45359237
_STANDARD_GRAVITY = 9.80665
_LBF = _POUND * _STANDARD_GRAVITY

LENGTH: Mapping[str, float] = {"m": 1.0, "cm": 0.01, "mm": 1e-3, "in": _INCH, "ft": _FOOT}
AREA: Mapping[str, float] = {"m2": 1.0, "cm2": 1e-4, "in2": _INCH**2, "ft2": _FOOT**2}
MASS: Mapping[str, float] = {"kg": 1.0, "g": 1e-3, "lb": _POUND, "oz": _POUND / 16.0}
FORCE: Mapping[str, float] = {
    "N": 1.0,
    "kgf": _STANDARD_GRAVITY,
    "gf": _STANDARD_GRAVITY * 1e-3,
    "lbf": _LBF,
    "ozf": _LBF / 16.0,
}
INERTIA: Mapping[str, float] = {
    "kg_m2": 1.0,
    "g_cm2": 1e-7,
    "lb_in2": _POUND * _INCH**2,
    "lb_ft2": _POUND * _FOOT**2,
    "slug_ft2": _LBF / _FOOT * _FOOT**2,
}
ANGLE: Mapping[str, float] = {"rad": 1.0, "deg": math.pi / 180.0}
PER_ANGLE: Mapping[str, float] = {"per_rad": 1.0, "per_deg": 180.0 / math.pi}
ANGULAR_RATE: Mapping[str, float] = {"rad_per_s": 1.0, "deg_per_s": math.pi / 180.0}
TIME: Mapping[str, float] = {"s": 1.0, "ms": 1e-3, "min": 60.0}
VOLTAGE: Mapping[str, float] = {"V": 1.0, "mV": 1e-3}
CURRENT: Mapping[str, float] = {"A": 1.0, "mA": 1e-3}
POWER: Mapping[str, float] = {"W": 1.0, "kW": 1e3}
CHARGE: Mapping[str, float] = {"C": 1.0, "Ah": 3600.0, "mAh": 3.6}
RESISTANCE: Mapping[str, float] = {"ohm": 1.0, "mohm": 1e-3}
SPEED: Mapping[str, float] = {
    "m_per_s": 1.0,
    "ft_per_s": _FOOT,
    "kt": 1852.0 / 3600.0,
    "km_per_h": 1.0 / 3.6,
}
ACCELERATION: Mapping[str, float] = {"m_per_s2": 1.0, "ft_per_s2": _FOOT}
DENSITY: Mapping[str, float] = {"kg_per_m3": 1.0, "slug_per_ft3": (_LBF / _FOOT) / _FOOT**3}
STIFFNESS: Mapping[str, float] = {"N_per_m": 1.0, "lbf_per_in": _LBF / _INCH}
DAMPING: Mapping[str, float] = {"N_s_per_m": 1.0, "lbf_s_per_in": _LBF / _INCH}
ROT_DAMPING: Mapping[str, float] = {"N_m_s_per_rad": 1.0}
TORQUE_PER_THRUST: Mapping[str, float] = {"Nm_per_N": 1.0}
PWM: Mapping[str, float] = {"us": 1.0}
FRACTION: Mapping[str, float] = {"frac": 1.0, "pct": 0.01}

UnitTable = Mapping[str, Mapping[str, float]]


def _scale(value: Any, factor: float, key: str) -> Any:
    """Multiply a number or a (nested) list of numbers by ``factor``.

    Strings (e.g. ``TODO``) and other types are returned unchanged so the schema reports them.
    """
    if isinstance(value, bool):
        return value
    if isinstance(value, int | float):
        return float(value) * factor
    if isinstance(value, list):
        return [_scale(v, factor, key) for v in value]
    return value


def convert_quantities(
    data: Mapping[str, Any], fields: UnitTable, plain_fields: Collection[str] = ()
) -> dict[str, Any]:
    """Replace ``<field>_<unit>`` keys with ``<field>`` in SI.

    Raises ValueError (turned into a pydantic validation error) when a quantity has no
    suffix, an unknown suffix, or is given twice with different suffixes.
    """
    out = dict(data)
    for base, units in fields.items():
        allowed = ", ".join(f"{base}_{u}" for u in units)
        if base in out:
            raise ValueError(f"'{base}' needs an explicit unit suffix; use one of: {allowed}")
        found = [(f"{base}_{u}", factor) for u, factor in units.items() if f"{base}_{u}" in out]
        if len(found) > 1:
            keys = ", ".join(k for k, _ in found)
            raise ValueError(f"'{base}' given more than once ({keys}); keep exactly one")
        if found:
            key, factor = found[0]
            out[base] = _scale(out.pop(key), factor, key)
        else:
            for key in out:
                if (
                    key.startswith(base + "_")
                    and key not in plain_fields
                    and key not in _other_field_names(fields, base)
                ):
                    unit = key[len(base) + 1 :]
                    raise ValueError(f"unknown unit '{unit}' in '{key}'; use one of: {allowed}")
    return out


def _other_field_names(fields: UnitTable, base: str) -> set[str]:
    """Keys belonging to other quantity fields that happen to start with ``base_``."""
    names: set[str] = set()
    for other, units in fields.items():
        if other != base and other.startswith(base + "_"):
            names.update(f"{other}_{u}" for u in units)
            names.add(other)
    return names


def to_si(value: float, unit: str, table: Mapping[str, float]) -> float:
    """Convert a single value, e.g. ``to_si(15, "lb", MASS)``."""
    return value * table[unit]


def from_si(value: float, unit: str, table: Mapping[str, float]) -> float:
    """Inverse of :func:`to_si`."""
    return value / table[unit]
