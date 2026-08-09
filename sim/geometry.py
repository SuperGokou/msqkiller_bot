"""Geometry helpers shared by sensors, emitters and tracking.

Conventions
-----------
World frame: right-handed, +Z up.
Camera frame: CV convention — +Z optical axis (forward, into scene),
+X right, +Y down. ``R`` maps world to camera: ``p_cam = R @ (p_world - C)``.
"""
from __future__ import annotations

import numpy as np

WORLD_UP = np.array([0.0, 0.0, 1.0])


def normalize(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v)
    if n < 1e-12:
        return v
    return v / n


def look_at_rotation(eye: np.ndarray, target: np.ndarray,
                     world_up: np.ndarray = WORLD_UP) -> np.ndarray:
    """Rotation R (world->camera) for a camera at ``eye`` looking at ``target``.

    Rows of R are the camera axes expressed in world coords: [right, down, forward].
    """
    eye = np.asarray(eye, dtype=float)
    target = np.asarray(target, dtype=float)
    forward = normalize(target - eye)              # +Z_cam
    if abs(np.dot(forward, normalize(world_up))) > 0.999:
        world_up = np.array([0.0, 1.0, 0.0])       # avoid degenerate up
    right = normalize(np.cross(forward, world_up))  # +X_cam
    down = np.cross(forward, right)                 # +Y_cam (already unit)
    return np.stack([right, down, forward], axis=0)


def az_el_to_dir(az: float, el: float) -> np.ndarray:
    """Unit direction from azimuth (around +Z, from +X) and elevation (from XY plane)."""
    ce = np.cos(el)
    return np.array([ce * np.cos(az), ce * np.sin(az), np.sin(el)])


def dir_to_az_el(d: np.ndarray) -> tuple[float, float]:
    d = normalize(np.asarray(d, dtype=float))
    az = np.arctan2(d[1], d[0])
    el = np.arcsin(np.clip(d[2], -1.0, 1.0))
    return float(az), float(el)


def angle_between(a: np.ndarray, b: np.ndarray) -> float:
    """Unsigned angle (rad) between two vectors."""
    a = normalize(np.asarray(a, dtype=float))
    b = normalize(np.asarray(b, dtype=float))
    return float(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0)))


def wrap_angle(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return float((a + np.pi) % (2 * np.pi) - np.pi)


def triangulate_rays(origins: np.ndarray, dirs: np.ndarray) -> np.ndarray:
    """Least-squares closest 3D point to a set of rays.

    Solves ``min_x sum_i || (I - d_i d_i^T)(x - o_i) ||^2``.

    Parameters
    ----------
    origins : (N, 3) ray origins.
    dirs    : (N, 3) ray directions (need not be unit).
    """
    origins = np.atleast_2d(np.asarray(origins, dtype=float))
    dirs = np.atleast_2d(np.asarray(dirs, dtype=float))
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for o, d in zip(origins, dirs):
        d = normalize(d)
        P = np.eye(3) - np.outer(d, d)
        A += P
        b += P @ o
    return np.linalg.lstsq(A, b, rcond=None)[0]
