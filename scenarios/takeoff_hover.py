"""Take off and hover at full payload.

python -m scenarios.takeoff_hover aircraft/v1-tandem.yaml
"""

from __future__ import annotations

import sys

from scenarios.common import Scenario, main_wrapper

# Pass/fail criteria (test settings, not aircraft data)
TARGET_ALT_M = 10.0
CLIMB_RC = 1800
CLIMB_TIMEOUT_S = 40.0
SETTLE_S = 5.0
HOLD_S = 20.0
MAX_ALT_ERROR_M = 1.5
MAX_TILT_DEG = 10.0
MAX_DRIFT_M = 3.0


def body(s: Scenario) -> None:
    s.check(
        "full payload aboard",
        s.truth.payload_mass > 0 or s.sim.config.aircraft.mass.payload.mass == 0,
        f"payload {s.truth.payload_mass:.1f} kg",
    )
    if not s.takeoff(TARGET_ALT_M, CLIMB_RC, CLIMB_TIMEOUT_S):
        return
    s.set_mode("QLOITER")
    s.hold(SETTLE_S, TARGET_ALT_M)
    stats = s.hold(HOLD_S, TARGET_ALT_M)
    s.check(
        "altitude hold",
        stats.max_alt_error <= MAX_ALT_ERROR_M,
        f"max error {stats.max_alt_error:.2f} m (limit {MAX_ALT_ERROR_M})",
    )
    s.check(
        "attitude",
        stats.max_tilt_deg <= MAX_TILT_DEG,
        f"max tilt {stats.max_tilt_deg:.1f} deg (limit {MAX_TILT_DEG})",
    )
    s.check(
        "position hold",
        stats.max_drift <= MAX_DRIFT_M,
        f"max drift {stats.max_drift:.2f} m (limit {MAX_DRIFT_M})",
    )
    sat = [m for m, v in s.truth.motor_saturated.items() if v]
    s.check("no motor saturated in hover", not sat, f"saturated: {sat or 'none'}")


if __name__ == "__main__":
    sys.exit(main_wrapper("takeoff_hover", __doc__ or "", body))
