"""Human-readable sanity check of an aircraft: masses, CG, thrust-to-weight, estimates."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from lift_config.loader import LoadedAircraft
from lift_config.schema import Environment
from lift_config.units import FORCE, LENGTH, MASS
from physics.battery import Battery
from physics.mass import aircraft_mass
from physics.motor import MotorPerformance

_LB = MASS["lb"]
_IN = LENGTH["in"]
_LBF = FORCE["lbf"]
_SAG_ITERATIONS = 50  # fixed-point iterations for V = OCV - I(V) R (numerical)


@dataclass(frozen=True)
class PowerPoint:
    """All motors at one throttle, battery at one state of charge, after sag."""

    throttle: float
    voltage: float
    current: float
    thrust: dict[str, float]
    vertical: float


@dataclass(frozen=True)
class AircraftSummary:
    loaded: LoadedAircraft
    gravity: float
    full_power: PowerPoint
    full_power_low_battery: PowerPoint
    hover: PowerPoint | None
    weight_full: float
    weight_empty: float

    @property
    def hover_tw_full(self) -> float:
        return self.full_power.vertical / self.weight_full

    @property
    def hover_tw_low_battery(self) -> float:
        return self.full_power_low_battery.vertical / self.weight_full

    @property
    def hover_tw_empty(self) -> float:
        return self.full_power.vertical / self.weight_empty


def vertical_factor(loaded: LoadedAircraft, motor_id: str) -> float:
    """Upward force per newton of thrust in hover (wing turning applied if washed)."""
    ac = loaded.aircraft
    motor = next(m for m in ac.motors if m.id == motor_id)
    if motor.wash_wing is None:
        return -motor.thrust_direction[2]
    wing = next(w for w in ac.wings if w.id == motor.wash_wing)
    return -wing.wing_lift_factor * wing.hover_force_direction[2]


def power_point(loaded: LoadedAircraft, throttle: float, state_of_charge: float) -> PowerPoint:
    battery = Battery(loaded.battery)
    battery.reset(state_of_charge)
    perfs = {m.id: MotorPerformance(loaded.motor_models[m.model]) for m in loaded.aircraft.motors}
    voltage = battery.open_circuit_voltage()
    current = 0.0
    for _ in range(_SAG_ITERATIONS):
        current = loaded.aircraft.avionics_current + sum(
            p.at(throttle, voltage)[1] for p in perfs.values()
        )
        voltage = battery.terminal_voltage(current)
    thrust = {mid: p.at(throttle, voltage)[0] for mid, p in perfs.items()}
    vertical = sum(t * vertical_factor(loaded, mid) for mid, t in thrust.items())
    return PowerPoint(throttle, voltage, current, thrust, vertical)


def hover_point(loaded: LoadedAircraft, weight: float) -> PowerPoint | None:
    """Equal-throttle hover at full battery, by bisection; None if it cannot hover."""
    if power_point(loaded, 1.0, 1.0).vertical < weight:
        return None
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if power_point(loaded, mid, 1.0).vertical < weight:
            lo = mid
        else:
            hi = mid
    return power_point(loaded, hi, 1.0)


def summarize(loaded: LoadedAircraft, env: Environment) -> AircraftSummary:
    mass = loaded.aircraft.mass
    weight_full = aircraft_mass(mass, mass.payload.mass).mass * env.gravity
    weight_empty = mass.empty * env.gravity
    return AircraftSummary(
        loaded=loaded,
        gravity=env.gravity,
        full_power=power_point(loaded, 1.0, 1.0),
        full_power_low_battery=power_point(loaded, 1.0, 0.2),
        hover=hover_point(loaded, weight_full),
        weight_full=weight_full,
        weight_empty=weight_empty,
    )


def _vec_in(v: np.ndarray) -> str:
    return "[" + ", ".join(f"{c / _IN:+.1f}" for c in v) + "] in"


def format_summary(s: AircraftSummary, list_estimates: bool = False) -> str:
    ld = s.loaded
    ac = ld.aircraft
    full = aircraft_mass(ac.mass, ac.mass.payload.mass)
    empty = aircraft_mass(ac.mass, 0.0)
    lines = [
        f"Aircraft {ac.name}  ({ld.path})",
        f"  mass   empty {empty.mass:6.2f} kg ({empty.mass / _LB:5.1f} lb)"
        f"   payload {ac.mass.payload.mass:6.2f} kg ({ac.mass.payload.mass / _LB:5.1f} lb)"
        f"   total {full.mass:6.2f} kg ({full.mass / _LB:5.1f} lb)",
        f"  payload/empty ratio {ac.mass.payload.mass / ac.mass.empty:.2f} : 1",
        f"  CG     empty {_vec_in(empty.cg)}   full {_vec_in(full.cg)}",
        f"  battery {ld.battery.name}: {ld.battery.cells_in_series}S "
        f"{ld.battery.capacity / 3.6:.0f} mAh, R {ld.battery.internal_resistance * 1e3:.0f} mOhm",
        "  motors (full throttle, full battery, after sag):",
    ]
    for m in ac.motors:
        t = s.full_power.thrust[m.id]
        lines.append(
            f"    {m.id:<10} {m.model:<18} {t:7.1f} N ({t / _LBF:5.1f} lbf)"
            f"  vertical factor {vertical_factor(ld, m.id):.2f}  ch {m.servo_channel}"
        )
    fp = s.full_power
    lines += [
        f"  full power: {fp.voltage:.1f} V, {fp.current:.0f} A, vertical force {fp.vertical:.0f} N"
        f" ({fp.vertical / _LBF:.1f} lbf)",
        f"  hover thrust/weight  full load {s.hover_tw_full:.2f}   empty {s.hover_tw_empty:.2f}"
        f"   full load at 20% battery {s.hover_tw_low_battery:.2f}",
    ]
    if s.hover is None:
        lines.append("  !! CANNOT HOVER at full load: vertical force at full power < weight")
    else:
        h = s.hover
        endurance = ld.battery.capacity / h.current / 60.0
        lines.append(
            f"  hover at full load (equal throttle, full battery): throttle {h.throttle:.0%}, "
            f"{h.current:.0f} A, {h.voltage * h.current / 1e3:.1f} kW "
            f"(~{endurance:.1f} min on 100% of capacity, rough)"
        )
        for m in ac.motors:
            model = ld.motor_models[m.model]
            for limit in model.time_limits:
                if h.thrust[m.id] >= limit.thrust:
                    lines.append(
                        f"  !! motor {m.id}: hover thrust {h.thrust[m.id]:.0f} N exceeds its "
                        f"{limit.max_duration:.0f} s limit level ({limit.thrust:.0f} N)"
                    )
    by_file = Counter(e.file for e in ld.estimates)
    lines.append(f"  values marked ESTIMATE: {len(ld.estimates)}")
    for path, n in sorted(by_file.items()):
        lines.append(f"    {n:3d} in {_short(path)}")
    if list_estimates:
        for e in ld.estimates:
            lines.append(f"      {_short(e.file)}:{e.line}  {e.key}")
    return "\n".join(lines)


def _short(path: Path) -> str:
    return f"{path.parent.name}/{path.name}"
