"""Hold position in QLOITER while a crosswind steps on (physics-side wind).

ArduPilot's JSON backend does not take wind, so the flight controller only sees the wind
through the aircraft's motion, as on the real aircraft.

    python -m scenarios.crosswind aircraft/v1-tandem.yaml [--wind 8]
"""

from __future__ import annotations

import sys

from scenarios.common import Scenario, main_wrapper

TARGET_ALT_M = 10.0
CLIMB_RC = 1800
CLIMB_TIMEOUT_S = 40.0
PRE_HOLD_S = 10.0
WIND_EAST_M_S = 6.0
WIND_HOLD_S = 30.0
MAX_DRIFT_M = 5.0
MAX_TILT_DEG = 25.0
MAX_ALT_ERROR_M = 2.0


def body(s: Scenario) -> None:
    if not s.takeoff(TARGET_ALT_M, CLIMB_RC, CLIMB_TIMEOUT_S):
        return
    s.set_mode("QLOITER")
    s.hold(PRE_HOLD_S, TARGET_ALT_M)
    with s.bridge.lock:
        s.sim.set_wind((0.0, WIND_EAST_M_S, 0.0))
    stats = s.hold(WIND_HOLD_S, TARGET_ALT_M)
    s.check(
        "position hold in crosswind",
        stats.max_drift <= MAX_DRIFT_M,
        f"max drift {stats.max_drift:.2f} m in {WIND_EAST_M_S} m/s (limit {MAX_DRIFT_M})",
    )
    s.check(
        "attitude in crosswind",
        stats.max_tilt_deg <= MAX_TILT_DEG,
        f"max tilt {stats.max_tilt_deg:.1f} deg (limit {MAX_TILT_DEG})",
    )
    s.check(
        "altitude in crosswind",
        stats.max_alt_error <= MAX_ALT_ERROR_M,
        f"max error {stats.max_alt_error:.2f} m (limit {MAX_ALT_ERROR_M})",
    )


if __name__ == "__main__":
    sys.exit(main_wrapper("crosswind", __doc__ or "", body))
