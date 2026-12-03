from pathlib import Path
from typing import Any

import pytest

from lift_config import ConfigError, load_aircraft, load_environment
from lift_config.__main__ import main
from lift_config.gen_params import format_parm, generate_params
from lift_config.summary import summarize
from tests.conftest import REPO, AircraftWriter


def test_duplicate_yaml_key_rejected(make_aircraft: AircraftWriter, data_root: Path) -> None:
    path = make_aircraft(lambda d: None)
    path.write_text(path.read_text() + "battery: test-sag\n")
    with pytest.raises(ConfigError, match="duplicate key 'battery'"):
        load_aircraft(path)


def test_summary_hand_checkable(data_root: Path) -> None:
    ac = load_aircraft(data_root / "aircraft" / "testquad.yaml")
    s = summarize(ac, load_environment(data_root / "environment" / "test.yaml"))
    # 4 vertical motors x 40 N at 20 V (ideal battery) vs 2 kg x 10 m/s^2
    assert s.full_power.vertical == pytest.approx(160.0)
    assert s.hover_tw_full == pytest.approx(8.0)
    assert s.hover is not None
    assert s.hover.throttle == pytest.approx(0.125, abs=1e-6)


def test_summary_applies_wing_lift_factor(make_aircraft: AircraftWriter, data_root: Path) -> None:
    from tests.physics_helpers import tilted_wing_variant

    ac = load_aircraft(make_aircraft(tilted_wing_variant(0.9)))
    s = summarize(ac, load_environment(data_root / "environment" / "test.yaml"))
    assert s.full_power.vertical == pytest.approx(0.9 * 160.0)


def test_params_mapping(make_aircraft: AircraftWriter) -> None:
    def add_surface(d: dict[str, Any]) -> None:
        d["surfaces"] = [
            {
                "id": "s",
                "position_m": [0, 0, 0],
                "hinge_axis": [0, 1, 0],
                "force_direction": [0, 0, -1],
                "area_m2": 0.01,
                "cl_delta_per_rad": 2.0,
                "deflection_min_deg": -20,
                "deflection_max_deg": 20,
                "max_rate_deg_per_s": 100,
                "in_prop_wash": False,
                "servo_channel": 7,
                "pwm_min_us": 1100,
                "pwm_max_us": 1900,
                "pwm_trim_us": 1520,
                "ap_function": 4,
                "ap_reversed": True,
            }
        ]
        d["ardupilot_params"] = {"Q_ENABLE": 1}

    loaded = load_aircraft(make_aircraft(add_surface))
    p = generate_params(loaded)
    assert p["SERVO1_FUNCTION"] == 33
    assert p["SERVO1_TRIM"] == 1000
    assert p["SERVO7_FUNCTION"] == 4
    assert p["SERVO7_TRIM"] == 1520
    assert p["SERVO7_REVERSED"] == 1
    assert p["SERVO5_FUNCTION"] == 0  # unused channels are cleared
    assert p["SERVO16_FUNCTION"] == 0
    assert "SERVO17_FUNCTION" not in p
    assert p["BATT_CAPACITY"] == 10000
    assert p["Q_ENABLE"] == 1
    text = format_parm(loaded, p)
    assert text.index("SERVO9_FUNCTION") < text.index("SERVO10_FUNCTION")


def test_params_clash_rejected(make_aircraft: AircraftWriter) -> None:
    def clash(d: dict[str, Any]) -> None:
        d["ardupilot_params"] = {"SERVO1_FUNCTION": 4}

    with pytest.raises(ConfigError, match="SERVO1_FUNCTION"):
        generate_params(load_aircraft(make_aircraft(clash)))


def test_cli_repo_files_pass(capsys: pytest.CaptureFixture[str]) -> None:
    assert main([]) == 0
    out = capsys.readouterr().out
    assert "INCOMPLETE" in out and "eV10.yaml" in out


def test_cli_rejects_aircraft_using_todo_motor(
    make_aircraft: AircraftWriter, capsys: pytest.CaptureFixture[str]
) -> None:
    def todo(d: dict[str, Any]) -> None:
        d["motors"][0]["model"] = "test-todo"

    assert main([str(make_aircraft(todo)), "--quiet"]) == 1
    assert "still TODO" in capsys.readouterr().err


def test_v1_params_generate() -> None:
    p = generate_params(load_aircraft(REPO / "aircraft" / "v1-tandem.yaml"))
    assert p["Q_ENABLE"] == 1
    # v1 releases payload with an ArduPilot gripper servo (function 28) on channel 9.
    assert p["SERVO9_FUNCTION"] == 28
    assert (p["GRIP_ENABLE"], p["GRIP_GRAB"], p["GRIP_RELEASE"]) == (1, 1000, 2000)
