"""Flatten simulator outputs into CSV rows."""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import IO, Any

from physics.sim import SimOutput


def flatten(out: SimOutput) -> dict[str, Any]:
    roll, pitch, yaw = out.euler
    row: dict[str, Any] = {
        "time_s": round(out.time, 6),
        "north_m": out.position_ned[0],
        "east_m": out.position_ned[1],
        "down_m": out.position_ned[2],
        "vn_m_s": out.velocity_ned[0],
        "ve_m_s": out.velocity_ned[1],
        "vd_m_s": out.velocity_ned[2],
        "roll_deg": math.degrees(roll),
        "pitch_deg": math.degrees(pitch),
        "yaw_deg": math.degrees(yaw),
        "p_rad_s": out.gyro_body[0],
        "q_rad_s": out.gyro_body[1],
        "r_rad_s": out.gyro_body[2],
        "ax_m_s2": out.accel_body[0],
        "ay_m_s2": out.accel_body[1],
        "az_m_s2": out.accel_body[2],
        "airspeed_m_s": out.airspeed,
        "battery_V": out.battery_voltage,
        "battery_A": out.battery_current,
        "state_of_charge": out.state_of_charge,
        "payload_kg": out.payload_mass,
        "on_ground": int(out.on_ground),
    }
    for mid, t in out.motor_thrust.items():
        row[f"{mid}_thrust_N"] = t
        row[f"{mid}_throttle"] = out.motor_throttle[mid]
        row[f"{mid}_saturated"] = int(out.motor_saturated[mid])
        row[f"{mid}_limit_exceeded"] = int(out.motor_limit_exceeded[mid])
    for sid, d in out.surface_deflection.items():
        row[f"{sid}_deg"] = math.degrees(d)
    return row


class CsvLogger:
    """Writes one row per call to :meth:`log`, at most ``rate_hz`` rows per sim second."""

    def __init__(self, path: Path, rate_hz: float) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._file: IO[str] = path.open("w", newline="", encoding="utf-8")
        self._writer: csv.DictWriter[str] | None = None
        self._period = 1.0 / rate_hz
        self._next = 0.0

    def log(self, out: SimOutput, extra: dict[str, Any] | None = None) -> None:
        if out.time + 1e-9 < self._next:
            return
        self._next = out.time + self._period
        row = flatten(out) | (extra or {})
        if self._writer is None:
            self._writer = csv.DictWriter(self._file, fieldnames=list(row))
            self._writer.writeheader()
        self._writer.writerow(row)

    def close(self) -> None:
        self._file.close()
