import json
import socket
import struct
from pathlib import Path

import pytest

from sitl_bridge import (
    MAGIC_16,
    MAGIC_32,
    Bridge,
    pack_servo_packet,
    parse_servo_packet,
    state_message,
)
from tests.physics_helpers import make_sim

REQUIRED = {"timestamp", "imu", "position", "velocity", "quaternion"}


def test_servo_packet_layout_matches_sitl() -> None:
    """uint16 magic, uint16 frame_rate, uint32 frame_count, uint16 pwm[16], little-endian."""
    pwm = tuple(range(1000, 1016))
    data = pack_servo_packet(400, 7, pwm)
    assert len(data) == 2 + 2 + 4 + 16 * 2
    assert data[:2] == struct.pack("<H", 18458)
    pkt = parse_servo_packet(data)
    assert pkt is not None
    assert (pkt.frame_rate, pkt.frame_count, pkt.pwm) == (400, 7, pwm)


def test_32_channel_packet() -> None:
    data = pack_servo_packet(1200, 1, tuple([1500] * 32))
    assert len(data) == 72 and struct.unpack("<H", data[:2])[0] == MAGIC_32 == 29569
    pkt = parse_servo_packet(data)
    assert pkt is not None and len(pkt.pwm) == 32


def test_bad_magic_and_size_rejected() -> None:
    good = pack_servo_packet(400, 1, tuple([1000] * 16))
    assert parse_servo_packet(struct.pack("<H", MAGIC_16 + 1) + good[2:]) is None
    assert parse_servo_packet(good[:-2]) is None


def test_state_message_format(data_root: Path) -> None:
    out = make_sim(data_root / "aircraft" / "testquad.yaml", data_root).output()
    raw = state_message(out)
    assert raw.startswith(b"\n") and raw.endswith(b"\n")
    msg = json.loads(raw)
    assert msg.keys() >= REQUIRED
    assert set(msg["imu"]) == {"gyro", "accel_body"}
    assert len(msg["quaternion"]) == 4
    assert msg["imu"]["accel_body"][2] == pytest.approx(-10.0, abs=1e-3)  # at rest: -g


def test_lockstep_over_udp(data_root: Path) -> None:
    """A fake SITL sends servo packets; each gets one JSON reply that advances time."""
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)
    bridge = Bridge(sim, port=0, host="127.0.0.1", verbose=False)
    bridge.start()
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client.settimeout(2.0)
    try:
        times = []
        for frame in range(5):
            client.sendto(pack_servo_packet(400, frame, tuple([1000] * 16)), bridge.address)
            reply, _ = client.recvfrom(4096)
            times.append(json.loads(reply)["timestamp"])
        assert times == pytest.approx([0.0025 * (i + 1) for i in range(5)])
        # re-sent frame: same reply time, no physics step
        client.sendto(pack_servo_packet(400, 4, tuple([1000] * 16)), bridge.address)
        assert json.loads(client.recvfrom(4096)[0])["timestamp"] == pytest.approx(times[-1])
        # SITL restart: frame count goes back => physics reset
        client.sendto(pack_servo_packet(400, 0, tuple([1000] * 16)), bridge.address)
        assert json.loads(client.recvfrom(4096)[0])["timestamp"] == pytest.approx(0.0025)
    finally:
        client.close()
        bridge.stop()


def test_channel_mapping_from_yaml(data_root: Path) -> None:
    """Only the channel the yaml assigns to motor m1 (channel 1) spins it."""
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)
    bridge = Bridge(sim, port=0, host="127.0.0.1", verbose=False)
    try:
        pwm = [1000] * 16
        pwm[0] = 2000
        for frame in range(100):
            bridge.handle(pack_servo_packet(400, frame, tuple(pwm)))
        assert bridge.last_output is not None
        thrust = bridge.last_output.motor_thrust
        assert thrust["m1"] > 30 and thrust["m2"] == thrust["m3"] == thrust["m4"] == 0
    finally:
        bridge.stop()


def test_failing_callback_does_not_stop_bridge(data_root: Path) -> None:
    sim = make_sim(data_root / "aircraft" / "testquad.yaml", data_root)

    def broken(_out: object) -> None:
        raise ValueError("boom")

    bridge = Bridge(sim, port=0, host="127.0.0.1", on_output=[broken], verbose=False)
    try:
        assert bridge.handle(pack_servo_packet(400, 0, tuple([1000] * 16))) is not None
        assert bridge.handle(pack_servo_packet(400, 1, tuple([1000] * 16))) is not None
        assert bridge.callback_errors == 2
    finally:
        bridge.stop()
