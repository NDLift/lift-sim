import math

import numpy as np
import pytest

from physics.frames import cross, euler_from_quat, quat_from_euler, quat_to_dcm


def test_identity_is_level_north() -> None:
    assert np.allclose(quat_to_dcm(np.array([1.0, 0, 0, 0])), np.eye(3))


def test_pitch_up_points_nose_up() -> None:
    """NED: nose up means body x gains a negative (upward) z component."""
    dcm = quat_to_dcm(quat_from_euler(0.0, math.radians(30), 0.0))
    nose = dcm @ np.array([1.0, 0, 0])
    assert nose == pytest.approx([math.cos(math.radians(30)), 0, -0.5])


def test_roll_right_lowers_right_wing() -> None:
    dcm = quat_to_dcm(quat_from_euler(math.radians(30), 0.0, 0.0))
    right_wing = dcm @ np.array([0.0, 1, 0])
    assert right_wing[2] > 0  # positive down


def test_yaw_east() -> None:
    dcm = quat_to_dcm(quat_from_euler(0.0, 0.0, math.radians(90)))
    assert dcm @ np.array([1.0, 0, 0]) == pytest.approx([0, 1, 0], abs=1e-12)


def test_body_up_thrust_is_world_up_when_level() -> None:
    assert quat_to_dcm(np.array([1.0, 0, 0, 0])) @ np.array([0, 0, -1.0]) == pytest.approx(
        [0, 0, -1]
    )


@pytest.mark.parametrize("angles", [(0.1, -0.2, 0.3), (-1.0, 0.5, -2.5), (0.0, 1.2, 3.0)])
def test_euler_round_trip(angles: tuple[float, float, float]) -> None:
    assert euler_from_quat(quat_from_euler(*angles)) == pytest.approx(angles)


def test_cross_matches_numpy() -> None:
    a, b = np.array([1.0, -2, 3]), np.array([0.5, 4, -1])
    assert cross(a, b) == pytest.approx(np.cross(a, b))
