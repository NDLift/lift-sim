"""Builders shared by the physics tests."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from lift_config import load_aircraft, load_environment
from physics import Simulator


def make_sim(aircraft: Path, data_root: Path) -> Simulator:
    env = load_environment(data_root / "environment" / "test.yaml")
    return Simulator(load_aircraft(aircraft, data_root), env)


def tilted_wing_variant(eta: float) -> Any:
    """Modifier: all motors tilted 45 deg forward, blowing over one wing at the CG."""

    def modify(d: dict[str, Any]) -> None:
        d["wings"] = [
            {
                "id": "w",
                "position_m": [0, 0, 0],
                "area_m2": 0.2,
                "span_m": 1.0,
                "chord_m": 0.2,
                "cl0": 0.0,
                "cl_alpha_per_rad": 5.0,
                "cl_max": 1.2,
                "cd0": 0.02,
                "cd_90": 1.2,
                "oswald_efficiency": 0.8,
                "wing_lift_factor": eta,
                "hover_force_direction": [0, 0, -1],
            }
        ]
        for m in d["motors"]:
            m["thrust_direction"] = [0.7071, 0, -0.7071]
            m["wash_wing"] = "w"

    return modify
