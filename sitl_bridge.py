"""Bridge between the physics model and ArduPilot SITL's JSON backend.

Protocol (from libraries/SITL/examples/JSON/readme.md and libraries/SITL/SIM_JSON.{h,cpp}
in the ArduPilot tree - follow those files if anything here disagrees):

* The physics side listens on UDP port 9002 and replies to whatever address the servo
  packet came from (no target configuration needed).
* Servo packet from SITL, little-endian binary:
      uint16 magic = 18458, uint16 frame_rate, uint32 frame_count, uint16 pwm[16]
  or, with SERVO_32_ENABLE = 1:
      uint16 magic = 29569, uint16 frame_rate, uint32 frame_count, uint16 pwm[32]
  frame_rate is the timestep SITL asks for (1 / frame_rate seconds). frame_count increments
  every frame; it goes back to zero when SITL restarts (=> reset the physics). After 10 s
  without a reply SITL re-sends the same frame without incrementing the count.
* Reply: one JSON object per servo packet, preceded and terminated by "\\n". Required:
  timestamp (s, absolute physics time), imu.gyro (rad/s, body), imu.accel_body (m/s^2,
  body, specific force), position (m, NED), velocity (m/s, NED) and either attitude
  (roll, pitch, yaw rad) or quaternion (q1..q4 = w, x, y, z). Optional fields sent here:
  airspeed (m/s) and battery.voltage / battery.current (V, A).
* Wind is not sent: SIM_JSON ignores it ("wind is not supported yet for JSON sim").

Servo channel -> actuator mapping comes from the aircraft yaml (servo_channel fields).

Usage:
    python sitl_bridge.py aircraft/v1-tandem.yaml [--csv logs/run.csv] [--viz]
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from lift_config import ConfigError, load_aircraft, load_environment
from lift_config.loader import default_environment
from physics import SimOutput, Simulator
from physics.log import CsvLogger

# From libraries/SITL/SIM_JSON.h (servo_packet_16 / servo_packet_32, control_port).
MAGIC_16 = 18458
MAGIC_32 = 29569
FORMAT_16 = "<HHI16H"
FORMAT_32 = "<HHI32H"
DEFAULT_PORT = 9002

OutputCallback = Callable[[SimOutput], None]


@dataclass(frozen=True)
class ServoPacket:
    frame_rate: int
    frame_count: int
    pwm: tuple[int, ...]


def parse_servo_packet(data: bytes) -> ServoPacket | None:
    """Decode a SITL servo packet; None if the size or magic value is wrong."""
    for magic, fmt in ((MAGIC_16, FORMAT_16), (MAGIC_32, FORMAT_32)):
        if len(data) == struct.calcsize(fmt):
            fields = struct.unpack(fmt, data)
            if fields[0] != magic:
                return None
            return ServoPacket(fields[1], fields[2], tuple(fields[3:]))
    return None


def pack_servo_packet(frame_rate: int, frame_count: int, pwm: tuple[int, ...]) -> bytes:
    """Encode a servo packet exactly as SITL does (used by tests and fake SITL clients)."""
    if len(pwm) == 16:
        return struct.pack(FORMAT_16, MAGIC_16, frame_rate, frame_count, *pwm)
    if len(pwm) == 32:
        return struct.pack(FORMAT_32, MAGIC_32, frame_rate, frame_count, *pwm)
    raise ValueError("pwm must have 16 or 32 channels")


def state_message(out: SimOutput) -> bytes:
    """The JSON reply SITL expects, framed by newlines."""
    msg = {
        "timestamp": out.time,
        "imu": {
            "gyro": [float(v) for v in out.gyro_body],
            "accel_body": [float(v) for v in out.accel_body],
        },
        "position": [float(v) for v in out.position_ned],
        "velocity": [float(v) for v in out.velocity_ned],
        "quaternion": [float(v) for v in out.quaternion],
        "airspeed": out.airspeed,
        "battery": {"voltage": out.battery_voltage, "current": out.battery_current},
    }
    return ("\n" + json.dumps(msg, separators=(",", ":")) + "\n").encode("ascii")


class Bridge:
    """Runs the simulator in lockstep with SITL over UDP.

    Scenario code may change the simulation from another thread; wrap such changes in
    ``with bridge.lock:`` so they land between frames.
    """

    def __init__(
        self,
        sim: Simulator,
        port: int = DEFAULT_PORT,
        host: str = "0.0.0.0",
        on_output: list[OutputCallback] | None = None,
        verbose: bool = True,
    ) -> None:
        self.sim = sim
        self.lock = threading.Lock()
        self.on_output = list(on_output or [])
        self.verbose = verbose
        self.last_frame: int | None = None
        self.frames = 0
        self.missed = 0
        self.callback_errors = 0
        self.last_output: SimOutput | None = None
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, port))
        self._sock.settimeout(0.5)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def address(self) -> tuple[str, int]:
        host, port = self._sock.getsockname()
        return str(host), int(port)

    def handle(self, data: bytes) -> bytes | None:
        """Process one servo packet and return the reply (None if the packet is invalid)."""
        pkt = parse_servo_packet(data)
        if pkt is None or pkt.frame_rate == 0:
            self._log(f"ignored packet ({len(data)} bytes)")
            return None
        with self.lock:
            if self.last_frame is not None and pkt.frame_count < self.last_frame:
                self._log("SITL restarted (frame count went back): resetting physics")
                self.sim.reset()
                self.last_frame = None
            if self.last_frame is not None and pkt.frame_count == self.last_frame:
                out = self.sim.output()  # SITL re-sent the same frame: do not advance time
            else:
                if self.last_frame is not None and pkt.frame_count > self.last_frame + 1:
                    self.missed += pkt.frame_count - self.last_frame - 1
                out = self.sim.step(pkt.pwm, 1.0 / pkt.frame_rate)
                self.frames += 1
            self.last_frame = pkt.frame_count
            self.last_output = out
            for cb in self.on_output:
                try:
                    cb(out)
                except Exception as exc:  # a logger/viewer bug must not stall SITL
                    self.callback_errors += 1
                    if self.callback_errors == 1:
                        print(f"[bridge] output callback failed: {exc!r}", file=sys.stderr)
        return state_message(out)

    def serve_forever(self) -> None:
        self._log(f"listening on UDP {self.address[0]}:{self.address[1]}")
        connected = False
        last_report = time.monotonic()
        while not self._stop.is_set():
            try:
                data, addr = self._sock.recvfrom(1024)
            except TimeoutError:
                continue
            except OSError:
                if self._stop.is_set():
                    break
                raise
            reply = self.handle(data)
            if reply is None:
                continue
            if not connected:
                connected = True
                self._log(f"connected to SITL at {addr[0]}:{addr[1]}")
            self._sock.sendto(reply, addr)
            now = time.monotonic()
            if self.verbose and now - last_report > 5.0 and self.last_output is not None:
                o = self.last_output
                self._log(
                    f"t={o.time:7.1f}s alt={-o.position_ned[2]:6.2f}m "
                    f"V={o.battery_voltage:5.1f} I={o.battery_current:5.1f}A "
                    f"frames={self.frames} missed={self.missed}"
                )
                last_report = now

    def start(self) -> None:
        """Serve in a background thread."""
        self._thread = threading.Thread(target=self.serve_forever, name="sitl-bridge", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._sock.close()

    def _log(self, msg: str) -> None:
        if self.verbose:
            print(f"[bridge] {msg}", flush=True)


def build_simulator(aircraft: Path, environment: Path | None = None) -> Simulator:
    env_path = environment or default_environment(aircraft)
    return Simulator(load_aircraft(aircraft), load_environment(env_path))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("aircraft", type=Path)
    ap.add_argument("--environment", type=Path, help="default: environment/default.yaml")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--csv", type=Path, help="log simulator state to this CSV file")
    ap.add_argument("--csv-rate", type=float, default=50.0, help="CSV rows per sim second")
    ap.add_argument("--viz", action="store_true", help="live 3D view (needs meshcat)")
    args = ap.parse_args(argv)

    try:
        sim = build_simulator(args.aircraft, args.environment)
    except ConfigError as exc:
        print(f"invalid configuration:\n{exc}", file=sys.stderr)
        return 1

    callbacks: list[OutputCallback] = []
    logger = None
    if args.csv:
        logger = CsvLogger(args.csv, args.csv_rate)
        callbacks.append(logger.log)
    if args.viz:
        from viz.meshcat_view import MeshcatView

        callbacks.append(MeshcatView(sim.config).throttled_update)

    bridge = Bridge(sim, port=args.port, on_output=callbacks)
    try:
        bridge.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop()
        if logger is not None:
            logger.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
