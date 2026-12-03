import math

import numpy as np
import pytest

from physics.frames import quat_from_euler
from viz.geometry import arrow_transform, axis_rotation, body_pose, rotation_y_to


def test_ned_to_z_up() -> None:
    pose = body_pose(np.array([1.0, 2.0, -3.0]), np.array([1.0, 0, 0, 0]))
    assert pose[:3, 3] == pytest.approx([1.0, -2.0, 3.0])  # 3 m above ground is z = +3


def test_body_up_points_world_up_when_level() -> None:
    pose = body_pose(np.zeros(3), quat_from_euler(0, 0, 0))
    up_body_zup = np.array([0, 0, 1.0])  # FRD -z expressed in the flipped body frame
    assert pose[:3, :3] @ up_body_zup == pytest.approx([0, 0, 1])


def test_pitch_up_raises_nose() -> None:
    pose = body_pose(np.zeros(3), quat_from_euler(0, math.radians(30), 0))
    nose = pose[:3, :3] @ np.array([1.0, 0, 0])
    assert nose[2] > 0


@pytest.mark.parametrize("d", [[1, 0, 0], [0, 1, 0], [0, -1, 0], [0.3, -0.2, 0.9]])
def test_rotation_y_to(d: list[float]) -> None:
    target = np.array(d) / np.linalg.norm(d)
    rot = rotation_y_to(target)
    assert rot @ np.array([0, 1.0, 0]) == pytest.approx(target)
    assert rot.T @ rot == pytest.approx(np.eye(3), abs=1e-12)


def test_arrow_starts_at_origin() -> None:
    t = arrow_transform(np.zeros(3), np.array([0.0, 0, -1.0]), 2.0)  # FRD up
    assert t[:3, 3] == pytest.approx([0, 0, 1.0])  # centre half-way up in z-up frame


def test_axis_rotation() -> None:
    r = axis_rotation(np.array([0, 0, 1.0]), math.pi / 2)
    assert r @ np.array([1.0, 0, 0]) == pytest.approx([0, 1, 0])
