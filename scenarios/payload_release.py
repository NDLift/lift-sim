"""Release the payload in hover and check the aircraft re-stabilises.

The release goes through the flight controller (MAV_CMD_DO_GRIPPER -> payload servo) when
the aircraft yaml has payload_release; otherwise the sim drops the payload directly.

    python -m scenarios.payload_release aircraft/v1-tandem.yaml
"""

from __future__ import annotations

import sys

from pymavlink import mavutil

from scenarios.common import Scenario, main_wrapper

TARGET_ALT_M = 10.0
CLIMB_RC = 1800
CLIMB_TIMEOUT_S = 40.0
PRE_HOLD_S = 10.0
RELEASE_CONFIRM_S = 5.0
MAX_EXCURSION_M = 3.0  # altitude jump right after release
RECOVER_S = 10.0
RECOVERED_ALT_ERROR_M = 1.5
MAX_TILT_DEG = 20.0


def body(s: Scenario) -> None:
    if s.sim.config.aircraft.mass.payload.mass <= 0:
        s.check("payload configured", False, "aircraft yaml has no payload mass")
        return
    if not s.takeoff(TARGET_ALT_M, CLIMB_RC, CLIMB_TIMEOUT_S):
        return
    s.set_mode("QLOITER")
    s.hold(PRE_HOLD_S, TARGET_ALT_M)

    if s.sim.config.aircraft.payload_release is not None:
        # param1 = gripper instance (1), param2 = GRIPPER_ACTION_RELEASE (0)
        s.command_long(mavutil.mavlink.MAV_CMD_DO_GRIPPER, 1, 0)
        released = s.wait(RELEASE_CONFIRM_S, lambda: s.truth.payload_mass == 0)
        s.check(
            "flight controller released payload",
            released,
            "payload servo moved past release_above"
            if released
            else f"payload still aboard {RELEASE_CONFIRM_S} s after DO_GRIPPER",
        )
        if not released:
            return
    else:
        with s.bridge.lock:
            s.sim.release_payload()
        s.check("payload released by sim", True, "no payload_release in yaml")

    after = s.hold(RECOVER_S / 2, TARGET_ALT_M)
    s.check(
        "altitude excursion after release",
        after.max_alt_error <= MAX_EXCURSION_M,
        f"max {after.max_alt_error:.2f} m (limit {MAX_EXCURSION_M})",
    )
    settled = s.hold(RECOVER_S / 2, TARGET_ALT_M)
    s.check(
        "re-stabilised",
        settled.max_alt_error <= RECOVERED_ALT_ERROR_M and settled.max_tilt_deg <= MAX_TILT_DEG,
        f"alt error {settled.max_alt_error:.2f} m, tilt {settled.max_tilt_deg:.1f} deg",
    )


if __name__ == "__main__":
    sys.exit(main_wrapper("payload_release", __doc__ or "", body))
