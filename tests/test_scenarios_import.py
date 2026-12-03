"""Scenarios need SITL to run; here we only check they import and expose their criteria."""

import importlib

import pytest

SCENARIOS = ["takeoff_hover", "payload_release", "crosswind", "motor_saturation", "battery_sag"]


@pytest.mark.parametrize("name", SCENARIOS)
def test_scenario_module(name: str) -> None:
    mod = importlib.import_module(f"scenarios.{name}")
    assert callable(mod.body)
    assert mod.TARGET_ALT_M > 0
