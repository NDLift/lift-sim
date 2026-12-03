"""Shared harness for MAVLink-driven scenarios.

Each scenario:
  1. loads the aircraft yaml given on the command line and starts the physics bridge
     in-process (so it can change wind, read ground truth, etc.);
  2. writes the generated ArduPilot params and starts ArduPlane SITL through
     ``sim_vehicle.py -v ArduPlane -f JSON --no-mavproxy`` from $ARDUPILOT_HOME;
  3. connects with pymavlink and flies the test with RC overrides and MAVLink commands;
  4. logs simulator truth + MAVLink state to logs/<scenario>-<timestamp>.csv;
  5. prints PASS/FAIL per check and exits 1 if any check failed.

Pass/fail thresholds live at the top of each scenario file. They are test criteria, not
aircraft data. Time in scenarios is *simulation* time, so --speedup works.
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import subprocess
import sys
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

from pymavlink import mavutil

from lift_config.gen_params import write_parm
from physics import SimOutput, Simulator
from physics.log import CsvLogger
from sitl_bridge import Bridge, build_simulator

REPO = Path(__file__).resolve().parent.parent
MAVLINK_URL = "tcp:127.0.0.1:5760"  # SITL SERIAL0 when MAVProxy is not used

# ArduPlane mode numbers (ArduPlane/mode.h)
MODES = {
    "MANUAL": 0,
    "FBWA": 5,
    "GUIDED": 15,
    "QSTABILIZE": 17,
    "QHOVER": 18,
    "QLOITER": 19,
    "QLAND": 20,
    "QRTL": 21,
}

# MAVLink values logged next to the simulator truth (fixed so the CSV header is stable)
MAV_COLUMNS = (
    "mode",
    "armed",
    "ap_rel_alt_m",
    "ap_battery_V",
    "ap_battery_A",
    "ap_roll_deg",
    "ap_pitch_deg",
)

RC_MID = 1500
RC_LOW = 1000
RC_OVERRIDE_PERIOD_S = 0.1


@dataclass
class HoverStats:
    """Worst-case deviations seen while holding a hover."""

    max_alt_error: float = 0.0
    max_tilt_deg: float = 0.0
    max_drift: float = 0.0
    samples: int = 0


@dataclass
class Check:
    name: str
    passed: bool
    detail: str


@dataclass
class Scenario:
    name: str
    args: argparse.Namespace
    sim: Simulator
    bridge: Bridge
    mav: Any
    logger: CsvLogger
    checks: list[Check] = field(default_factory=list)
    mav_state: dict[str, Any] = field(default_factory=dict)
    statustexts: list[str] = field(default_factory=list)
    rc: dict[int, int] = field(default_factory=dict)
    _last_rc_send: float = 0.0

    # ------------------------------------------------------------------ state
    @property
    def truth(self) -> SimOutput:
        out = self.bridge.last_output
        return out if out is not None else self.sim.output()

    @property
    def sim_time(self) -> float:
        return self.truth.time

    @property
    def altitude(self) -> float:
        return float(-self.truth.position_ned[2])

    # ------------------------------------------------------------------- MAVLink
    def pump(self) -> None:
        """Read pending MAVLink messages and keep RC overrides alive."""
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None:
                break
            kind = msg.get_type()
            if kind == "HEARTBEAT" and msg.get_srcComponent() == 1:
                self.mav_state["mode"] = msg.custom_mode
                self.mav_state["armed"] = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
            elif kind == "GLOBAL_POSITION_INT":
                self.mav_state["ap_rel_alt_m"] = msg.relative_alt / 1000.0
            elif kind == "SYS_STATUS":
                self.mav_state["ap_battery_V"] = msg.voltage_battery / 1000.0
                self.mav_state["ap_battery_A"] = msg.current_battery / 100.0
            elif kind == "ATTITUDE":
                self.mav_state["ap_roll_deg"] = math.degrees(msg.roll)
                self.mav_state["ap_pitch_deg"] = math.degrees(msg.pitch)
            elif kind == "STATUSTEXT":
                text = msg.text
                self.statustexts.append(text)
                print(f"  [AP] {text}", flush=True)
        now = time.monotonic()
        if self.rc and now - self._last_rc_send > RC_OVERRIDE_PERIOD_S:
            channels = [self.rc.get(i, 0) for i in range(1, 9)]
            self.mav.mav.rc_channels_override_send(
                self.mav.target_system, self.mav.target_component, *channels
            )
            self._last_rc_send = now

    def wait(self, seconds: float, until: Callable[[], bool] | None = None) -> bool:
        """Advance ``seconds`` of sim time (or until ``until()``); True if ``until`` fired."""
        end = self.sim_time + seconds
        wall_deadline = time.monotonic() + seconds * 20 + 30
        while self.sim_time < end:
            self.pump()
            if until is not None and until():
                return True
            if time.monotonic() > wall_deadline:
                raise TimeoutError("simulation stalled (is SITL still running?)")
            time.sleep(0.01)
        return False

    def set_mode(self, mode: str, timeout: float = 10.0) -> bool:
        number = MODES[mode]
        self.mav.set_mode(number)
        ok = self.wait(timeout, lambda: self.mav_state.get("mode") == number)
        print(f"mode {mode}: {'ok' if ok else 'NOT CONFIRMED'}", flush=True)
        return ok

    def arm(self, timeout: float = 60.0) -> bool:
        """Retry arming until it sticks (pre-arm checks pass once the EKF is ready)."""
        deadline = self.sim_time + timeout
        while self.sim_time < deadline:
            self.mav.arducopter_arm()
            if self.wait(3.0, lambda: bool(self.mav_state.get("armed"))):
                print("armed", flush=True)
                return True
        return False

    def command_long(self, command: int, *params: float) -> None:
        p = [*params, 0, 0, 0, 0, 0, 0, 0][:7]
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component, command, 0, *p
        )

    # -------------------------------------------------------------------- results
    def check(self, name: str, passed: bool, detail: str) -> bool:
        self.checks.append(Check(name, passed, detail))
        print(f"  {'PASS' if passed else 'FAIL'}  {name}: {detail}", flush=True)
        return passed

    def hold(self, seconds: float, altitude: float) -> HoverStats:
        """Centre the sticks and record deviations from ``altitude`` and the start point."""
        self.rc.update({1: RC_MID, 2: RC_MID, 3: RC_MID, 4: RC_MID})
        start = self.truth.position_ned[:2].copy()
        stats = HoverStats()

        def sample() -> bool:
            o = self.truth
            roll, pitch, _ = o.euler
            stats.samples += 1
            stats.max_alt_error = max(stats.max_alt_error, abs(self.altitude - altitude))
            stats.max_tilt_deg = max(stats.max_tilt_deg, math.degrees(max(abs(roll), abs(pitch))))
            drift = float(math.dist(o.position_ned[:2], start))
            stats.max_drift = max(stats.max_drift, drift)
            return False

        self.wait(seconds, sample)
        return stats

    def takeoff(self, altitude: float, climb_rc: int, timeout: float) -> bool:
        """Arm in QHOVER and climb on the throttle stick to ``altitude`` (sim truth)."""
        self.rc = {1: RC_MID, 2: RC_MID, 3: RC_LOW, 4: RC_MID}
        if not self.set_mode("QHOVER"):
            return self.check("mode QHOVER", False, "mode change not confirmed")
        if not self.arm():
            prearm = [t for t in self.statustexts if "PreArm" in t or "Arm" in t][-5:]
            return self.check("arm", False, f"did not arm; last messages: {prearm}")
        self.rc[3] = climb_rc
        reached = self.wait(timeout, lambda: self.altitude >= altitude)
        self.rc[3] = RC_MID
        return self.check(
            "takeoff",
            reached,
            f"altitude {self.altitude:.1f} m after climb (target {altitude} m, {timeout} s)",
        )


def parse_args(description: str) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("aircraft", type=Path, help="aircraft yaml")
    ap.add_argument("--environment", type=Path, help="default: environment/default.yaml")
    ap.add_argument(
        "--ardupilot-home",
        type=Path,
        default=Path(os.environ.get("ARDUPILOT_HOME", REPO.parent / "ardupilot")),
    )
    ap.add_argument("--log-dir", type=Path, default=REPO / "logs")
    ap.add_argument("--speedup", type=int, default=1, help="SITL speedup (integer)")
    ap.add_argument("--sitl-output", action="store_true", help="show SITL's own output")
    return ap.parse_args()


def _start_sitl(
    args: argparse.Namespace, param_files: list[Path], log: Path
) -> subprocess.Popen[bytes]:
    sim_vehicle = args.ardupilot_home / "Tools" / "autotest" / "sim_vehicle.py"
    if not sim_vehicle.is_file():
        raise FileNotFoundError(f"{sim_vehicle} not found; set ARDUPILOT_HOME or --ardupilot-home")
    # sim_vehicle.py needs ArduPilot's own python tools: run it through its shebang (the
    # python on PATH) unless SIM_VEHICLE_PYTHON names one.
    interpreter = os.environ.get("SIM_VEHICLE_PYTHON")
    cmd = ([interpreter] if interpreter else []) + [
        str(sim_vehicle),
        "-v",
        "ArduPlane",
        "-f",
        "JSON",
        "--no-mavproxy",
        "-w",
        "--speedup",
        str(args.speedup),
    ]
    if (args.ardupilot_home / "build" / "sitl" / "bin" / "arduplane").is_file():
        cmd.append("--no-rebuild")
    for p in param_files:
        cmd += ["--add-param-file", str(p)]
    out = None if args.sitl_output else log.open("wb")
    print("starting SITL: " + " ".join(cmd), flush=True)
    return subprocess.Popen(
        cmd, cwd=args.ardupilot_home, stdout=out, stderr=subprocess.STDOUT, start_new_session=True
    )


@contextmanager
def run(name: str, args: argparse.Namespace) -> Iterator[Scenario]:
    """Bridge + SITL + MAVLink for one scenario; always tears everything down."""
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    args.log_dir.mkdir(parents=True, exist_ok=True)
    sim = build_simulator(args.aircraft, args.environment)
    logger = CsvLogger(args.log_dir / f"{name}-{stamp}.csv", rate_hz=20.0)
    params = write_parm(sim.config, REPO / "build" / f"{sim.config.aircraft.name}.parm")
    param_files = [REPO / "params" / "sitl-common.parm", params]
    tuning = REPO / "params" / f"{sim.config.aircraft.name}-tuning.parm"
    if tuning.is_file():
        param_files.append(tuning)

    scenario: Scenario | None = None

    def log_row(out: SimOutput) -> None:
        if scenario is not None:
            logger.log(out, {k: scenario.mav_state.get(k) for k in MAV_COLUMNS})

    bridge = Bridge(sim, on_output=[log_row], verbose=False)
    bridge.start()
    sitl = _start_sitl(args, param_files, args.log_dir / f"{name}-{stamp}-sitl.log")
    try:
        mav = _connect(sitl)
        scenario = Scenario(name, args, sim, bridge, mav, logger)
        print(f"connected; logging to {logger.path}", flush=True)
        yield scenario
    finally:
        _stop(sitl)
        bridge.stop()
        logger.close()


def _connect(sitl: subprocess.Popen[bytes], timeout: float = 120.0) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if sitl.poll() is not None:
            raise RuntimeError("SITL exited before MAVLink came up (see the -sitl.log file)")
        try:
            mav = mavutil.mavlink_connection(MAVLINK_URL, source_system=255)
            if mav.wait_heartbeat(timeout=5) is not None:
                mav.mav.request_data_stream_send(
                    mav.target_system,
                    mav.target_component,
                    mavutil.mavlink.MAV_DATA_STREAM_ALL,
                    10,
                    1,
                )
                return mav
        except (ConnectionRefusedError, OSError):
            time.sleep(1.0)
    raise TimeoutError("no MAVLink heartbeat from SITL")


def _stop(proc: subprocess.Popen[bytes]) -> None:
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)


def finish(s: Scenario) -> int:
    failed = [c for c in s.checks if not c.passed]
    print(
        f"\n{s.name}: {'PASS' if not failed and s.checks else 'FAIL'} "
        f"({len(s.checks) - len(failed)}/{len(s.checks)} checks passed); log {s.logger.path}"
    )
    return 0 if s.checks and not failed else 1


def main_wrapper(name: str, description: str, body: Callable[[Scenario], None]) -> int:
    args = parse_args(description)
    try:
        with run(name, args) as s:
            try:
                body(s)
            except TimeoutError as exc:
                s.check("scenario ran to completion", False, str(exc))
            return finish(s)
    except (FileNotFoundError, RuntimeError, TimeoutError) as exc:
        print(f"{name}: FAIL - could not run: {exc}", file=sys.stderr)
        return 1
