"""Battery pack: open-circuit voltage vs state of charge, internal resistance sag."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from lift_config.schema import BatteryModel


@dataclass
class Battery:
    model: BatteryModel
    state_of_charge: float = 1.0
    current: float = 0.0
    voltage: float = 0.0

    def __post_init__(self) -> None:
        self.voltage = self.open_circuit_voltage()

    def open_circuit_voltage(self, soc: float | None = None) -> float:
        s = self.state_of_charge if soc is None else soc
        cell = float(np.interp(s, self.model.state_of_charge, self.model.cell_voltage))
        return self.model.cells_in_series * cell

    def terminal_voltage(self, current: float, soc: float | None = None) -> float:
        return max(self.open_circuit_voltage(soc) - current * self.model.internal_resistance, 0.0)

    def reset(self, state_of_charge: float = 1.0) -> None:
        self.state_of_charge = state_of_charge
        self.current = 0.0
        self.voltage = self.open_circuit_voltage()

    def step(self, current: float, dt: float) -> None:
        """Draw ``current`` amps for dt seconds. The terminal voltage then reflects the sag."""
        self.current = current
        self.state_of_charge = max(self.state_of_charge - current * dt / self.model.capacity, 0.0)
        self.voltage = self.terminal_voltage(current)

    @property
    def consumed_mAh(self) -> float:
        return (1.0 - self.state_of_charge) * self.model.capacity / 3.6
