"""Long hover at full load: battery sags, ArduPilot must see the same voltage.

python -m scenarios.battery_sag aircraft/v1-tandem.yaml [--speedup 2]
"""

from __future__ import annotations

import sys

from lift_config.summary import power_point
from scenarios.common import Scenario, main_wrapper

TARGET_ALT_M = 10.0
CLIMB_RC = 1800
CLIMB_TIMEOUT_S = 40.0
HOVER_S = 120.0
COMPARE_EVERY_S = 5.0
MAX_VOLTAGE_MISMATCH_V = 0.5
MAX_ALT_ERROR_M = 2.0


def body(s: Scenario) -> None:
    if not s.takeoff(TARGET_ALT_M, CLIMB_RC, CLIMB_TIMEOUT_S):
        return
    s.set_mode("QLOITER")
    v_start = s.truth.battery_voltage
    soc_start = s.truth.state_of_charge
    worst_mismatch = 0.0
    max_alt_error = 0.0
    compared = 0
    for _ in range(int(HOVER_S / COMPARE_EVERY_S)):
        stats = s.hold(COMPARE_EVERY_S, TARGET_ALT_M)
        max_alt_error = max(max_alt_error, stats.max_alt_error)
        ap = s.mav_state.get("ap_battery_V")
        if ap is not None:
            compared += 1
            worst_mismatch = max(worst_mismatch, abs(ap - s.truth.battery_voltage))
    v_end = s.truth.battery_voltage
    soc_end = s.truth.state_of_charge
    s.check(
        "voltage sagged",
        v_end < v_start,
        f"{v_start:.2f} V -> {v_end:.2f} V, charge {soc_start:.0%} -> {soc_end:.0%}",
    )
    s.check(
        "ArduPilot sees sim battery voltage",
        compared > 0 and worst_mismatch <= MAX_VOLTAGE_MISMATCH_V,
        f"worst mismatch {worst_mismatch:.2f} V over {compared} comparisons "
        f"(limit {MAX_VOLTAGE_MISMATCH_V})",
    )
    s.check(
        "altitude held while sagging",
        max_alt_error <= MAX_ALT_ERROR_M,
        f"max error {max_alt_error:.2f} m (limit {MAX_ALT_ERROR_M})",
    )
    margin = power_point(s.sim.config, 1.0, soc_end)
    weight = s.sim.mass.mass * s.sim.env.gravity
    s.check(
        "thrust margin logged",
        True,
        f"at {soc_end:.0%} charge full power gives {margin.vertical / weight:.2f}x weight",
    )


if __name__ == "__main__":
    sys.exit(main_wrapper("battery_sag", __doc__ or "", body))
