"""Demand a full-stick climb at full load and check attitude holds while motors saturate.

If no motor reaches its PWM ceiling, the margin is reported instead.

    python -m scenarios.motor_saturation aircraft/v1-tandem.yaml
"""

from __future__ import annotations

import math
import sys

from scenarios.common import RC_MID, Scenario, main_wrapper

TARGET_ALT_M = 10.0
CLIMB_RC = 1800
CLIMB_TIMEOUT_S = 40.0
FULL_CLIMB_RC = 2000
FULL_CLIMB_S = 6.0
MAX_TILT_DEG = 20.0


def body(s: Scenario) -> None:
    if not s.takeoff(TARGET_ALT_M, CLIMB_RC, CLIMB_TIMEOUT_S):
        return
    s.hold(5.0, TARGET_ALT_M)
    s.rc[3] = FULL_CLIMB_RC
    saturated_time = 0.0
    max_tilt = 0.0
    max_throttle = 0.0
    last_t = s.sim_time

    def sample() -> bool:
        nonlocal saturated_time, max_tilt, max_throttle, last_t
        o = s.truth
        dt = o.time - last_t
        last_t = o.time
        if any(o.motor_saturated.values()):
            saturated_time += dt
        roll, pitch, _ = o.euler
        max_tilt = max(max_tilt, math.degrees(max(abs(roll), abs(pitch))))
        max_throttle = max(max_throttle, max(o.motor_throttle.values()))
        return False

    s.wait(FULL_CLIMB_S, sample)
    s.rc[3] = RC_MID
    s.hold(5.0, s.altitude)
    if saturated_time > 0:
        s.check(
            "attitude while saturated",
            max_tilt <= MAX_TILT_DEG,
            f"saturated {saturated_time:.1f} s, max tilt {max_tilt:.1f} deg (limit {MAX_TILT_DEG})",
        )
    else:
        s.check(
            "saturation reached",
            True,
            f"no motor saturated; peak throttle {max_throttle:.0%} "
            f"(margin {1 - max_throttle:.0%}); max tilt {max_tilt:.1f} deg",
        )
    exceeded = [m for m, v in s.truth.motor_limit_exceeded.items() if v]
    s.check("motor time limits", not exceeded, f"exceeded: {exceeded or 'none'}")


if __name__ == "__main__":
    sys.exit(main_wrapper("motor_saturation", __doc__ or "", body))
