"""Motor + propeller: PWM -> throttle -> thrust/current from the yaml performance table."""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from lift_config.schema import MotorInstance, MotorModel
from physics.frames import Vec


@dataclass(frozen=True)
class MotorPerformance:
    """Thrust and current vs (throttle, voltage) from one or more measured tables.

    Between table voltages: linear interpolation. Outside the table voltage range the
    nearest table is scaled by (V / V_table)^2 for both thrust and current: at fixed
    throttle, rpm scales ~V, thrust ~rpm^2 and shaft power ~rpm^3 (so current ~V^2).
    Within a table: linear in throttle, clamped to the table ends.
    """

    model: MotorModel

    def at(self, throttle: float, voltage: float) -> tuple[float, float]:
        tables = self.model.tables
        ref = None
        if voltage <= tables[0].voltage:
            ref = tables[0]
        elif voltage >= tables[-1].voltage:
            ref = tables[-1]
        if ref is not None:
            scale = (max(voltage, 0.0) / ref.voltage) ** 2
            t, i = self._table(ref.throttle, ref.thrust, ref.current, throttle)
            return t * scale, i * scale
        for lo, hi in itertools.pairwise(tables):
            if lo.voltage <= voltage <= hi.voltage:
                w = (voltage - lo.voltage) / (hi.voltage - lo.voltage)
                t0, i0 = self._table(lo.throttle, lo.thrust, lo.current, throttle)
                t1, i1 = self._table(hi.throttle, hi.thrust, hi.current, throttle)
                return t0 + w * (t1 - t0), i0 + w * (i1 - i0)
        raise AssertionError("unreachable: voltage tables are sorted")

    @staticmethod
    def _table(
        xs: tuple[float, ...], thrust: tuple[float, ...], current: tuple[float, ...], x: float
    ) -> tuple[float, float]:
        return float(np.interp(x, xs, thrust)), float(np.interp(x, xs, current))

    def max_thrust(self, voltage: float) -> float:
        return self.at(1.0, voltage)[0]


@dataclass
class Motor:
    """One motor on the aircraft: geometry from the aircraft yaml, data from its model."""

    instance: MotorInstance
    model: MotorModel
    performance: MotorPerformance = field(init=False)
    position: Vec = field(init=False)
    direction: Vec = field(init=False)
    torque_sign: float = field(init=False)
    throttle: float = 0.0
    thrust: float = 0.0
    current: float = 0.0
    saturated: bool = False
    failed: bool = False
    time_above: list[float] = field(init=False)
    limit_exceeded: bool = False

    def __post_init__(self) -> None:
        self.performance = MotorPerformance(self.model)
        self.position = np.array(self.instance.position)
        self.direction = np.array(self.instance.thrust_direction)
        self.torque_sign = 1.0 if self.instance.spin == "cw" else -1.0
        self.time_above = [0.0] * len(self.model.time_limits)

    @property
    def id(self) -> str:
        return self.instance.id

    @property
    def disk_area(self) -> float:
        return float(np.pi * (self.model.prop_diameter / 2) ** 2)

    def throttle_command(self, pwm: float) -> float:
        lo, hi = self.instance.pwm_min, self.instance.pwm_max
        return float(min(max((pwm - lo) / (hi - lo), 0.0), 1.0))

    def reset(self) -> None:
        self.throttle = self.thrust = self.current = 0.0
        self.saturated = self.limit_exceeded = False
        self.time_above = [0.0] * len(self.model.time_limits)

    def update(self, pwm: float, voltage: float, dt: float) -> None:
        """Advance the spin-up lag by dt and recompute thrust/current at ``voltage``."""
        cmd = 0.0 if self.failed else self.throttle_command(pwm)
        self.saturated = not self.failed and pwm >= self.instance.pwm_max
        alpha = 1.0 - math.exp(-dt / self.model.spinup_time_constant)  # exact first-order step
        self.throttle += alpha * (cmd - self.throttle)
        self.thrust, self.current = self.performance.at(self.throttle, voltage)
        for k, limit in enumerate(self.model.time_limits):
            self.time_above[k] = self.time_above[k] + dt if self.thrust >= limit.thrust else 0.0
            if self.time_above[k] > limit.max_duration:
                self.limit_exceeded = True

    def force(self) -> Vec:
        """Raw thrust force on the body (body frame), before any wing turning."""
        return self.thrust * self.direction

    def reaction_torque(self) -> Vec:
        return self.torque_sign * self.model.reaction_torque * self.thrust * self.direction
