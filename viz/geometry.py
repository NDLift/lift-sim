"""Pure geometry for the viewer: NED/FRD -> Meshcat (z-up) transforms. No meshcat import."""

from __future__ import annotations

import numpy as np

from physics.frames import Vec, quat_to_dcm

# Meshcat's world is right-handed with z up. NED (x north, y east, z down) maps to it by
# flipping y and z; the same flip takes FRD body axes to a z-up body frame.
FLIP: Vec = np.diag([1.0, -1.0, -1.0])


def homogeneous(rotation: Vec, translation: Vec) -> Vec:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = translation
    return t


def body_pose(position_ned: Vec, quaternion: Vec) -> Vec:
    """4x4 transform of the body (datum) in Meshcat world coordinates."""
    rot = FLIP @ quat_to_dcm(quaternion) @ FLIP
    return homogeneous(rot, FLIP @ position_ned)


def rotation_y_to(direction: Vec) -> Vec:
    """Rotation taking the +y axis (Meshcat cylinder axis) onto ``direction``."""
    d = direction / np.linalg.norm(direction)
    y = np.array([0.0, 1.0, 0.0])
    v = np.cross(y, d)
    c = float(y @ d)
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


def axis_rotation(axis: Vec, angle: float) -> Vec:
    """Rodrigues rotation about a unit axis."""
    a = axis / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def arrow_transform(origin_body: Vec, direction_body: Vec, length: float) -> Vec:
    """Transform for a unit-length y-axis cylinder drawn from origin along direction (body,
    z-up). Meshcat cylinders are centred, so the centre goes half a length out."""
    d = FLIP @ direction_body
    d = d / np.linalg.norm(d)
    rot = rotation_y_to(d)
    scale = np.diag([1.0, max(length, 1e-6), 1.0])
    return homogeneous(rot @ scale, FLIP @ origin_body + 0.5 * length * d)
