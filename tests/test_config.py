from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from lift_config import ConfigError, IncompleteConfigError, load_aircraft
from tests.conftest import REPO, AircraftWriter


def test_fixture_loads_in_si(data_root: Path) -> None:
    ac = load_aircraft(data_root / "aircraft" / "testquad.yaml")
    assert ac.aircraft.mass.empty == 2.0
    model = ac.motor_models["test-linear"]
    assert model.tables[1].thrust[-1] == 60.0
    assert ac.battery.capacity == pytest.approx(36000.0)  # 10 Ah in coulombs


def test_shipped_aircraft_loads() -> None:
    ac = load_aircraft(REPO / "aircraft" / "v1-tandem.yaml")
    total_lb = (ac.aircraft.mass.empty + ac.aircraft.mass.payload.mass) / 0.45359237
    assert total_lb == pytest.approx(75.0)
    assert ac.estimates, "estimated values should be listed"


def test_missing_field_reported(make_aircraft: AircraftWriter) -> None:
    def drop(d: dict[str, Any]) -> None:
        del d["battery"]

    with pytest.raises(ConfigError, match="battery: Field required"):
        load_aircraft(make_aircraft(drop))


def test_unknown_motor_model(make_aircraft: AircraftWriter) -> None:
    def bad(d: dict[str, Any]) -> None:
        d["motors"][0]["model"] = "does-not-exist"

    with pytest.raises(ConfigError, match=r"model 'does-not-exist'.*does not exist"):
        load_aircraft(make_aircraft(bad))


def test_todo_motor_referenced(make_aircraft: AircraftWriter) -> None:
    def todo(d: dict[str, Any]) -> None:
        d["motors"][0]["model"] = "test-todo"

    with pytest.raises(IncompleteConfigError, match=r"mass_kg.*tables\[0\]\.thrust_N\[1\]"):
        load_aircraft(make_aircraft(todo))


def test_duplicate_servo_channel(make_aircraft: AircraftWriter) -> None:
    def dup(d: dict[str, Any]) -> None:
        d["motors"][1]["servo_channel"] = 1

    with pytest.raises(ConfigError, match="servo channel 1 used by both 'm1' and 'm2'"):
        load_aircraft(make_aircraft(dup))


def test_bad_wash_wing_reference(make_aircraft: AircraftWriter) -> None:
    def bad(d: dict[str, Any]) -> None:
        d["motors"][0]["wash_wing"] = "nope"

    with pytest.raises(ConfigError, match="wash_wing 'nope' is not a wing id"):
        load_aircraft(make_aircraft(bad))


def test_unit_suffix_required(make_aircraft: AircraftWriter) -> None:
    def nosuffix(d: dict[str, Any]) -> None:
        d["mass"]["empty"] = d["mass"].pop("empty_kg")

    with pytest.raises(ConfigError, match="needs an explicit unit suffix"):
        load_aircraft(make_aircraft(nosuffix))


def test_wing_lift_factor_above_one_rejected(make_aircraft: AircraftWriter) -> None:
    def wing(d: dict[str, Any]) -> None:
        d["wings"] = [
            {
                "id": "w",
                "position_m": [0, 0, 0],
                "area_m2": 0.1,
                "span_m": 1.0,
                "chord_m": 0.1,
                "cl0": 0.0,
                "cl_alpha_per_rad": 5.0,
                "cl_max": 1.2,
                "cd0": 0.02,
                "cd_90": 1.2,
                "oswald_efficiency": 0.8,
                "wing_lift_factor": 1.1,
                "hover_force_direction": [0, 0, -1],
            }
        ]

    with pytest.raises(ConfigError, match="wing_lift_factor"):
        load_aircraft(make_aircraft(wing))


def test_unsorted_table_rejected(data_root: Path) -> None:
    path = data_root / "motors" / "test-linear.yaml"
    path.write_text(path.read_text().replace("[0.0, 0.5, 1.0]", "[0.0, 0.7, 0.5]", 1))
    with pytest.raises(ConfigError, match="throttle must be strictly increasing"):
        load_aircraft(data_root / "aircraft" / "testquad.yaml")
