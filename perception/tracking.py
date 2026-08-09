"""3D measurement formation and multi-target Kalman tracking.

* ``triangulate_measurements`` — associate per-camera pixel detections across
  views and produce 3D position measurements.
* ``KalmanFilter3D``         — constant-velocity filter, position measurements.
* ``Tracker``                — nearest-neighbour multi-target track manager.

This is intentionally lightweight; M1 swaps in Stone Soup (GNN/JPDA + UKF) for
the full data-link fusion. The interfaces here mirror what M1 will expose.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from itertools import combinations

import numpy as np
from scipy.optimize import linear_sum_assignment

from sim import geometry as geo
from sim.sensors import Camera, Detection


def triangulate_measurements(detections: dict[str, list[Detection]],
                             cameras: dict[str, Camera],
                             max_ray_gap: float = 0.15) -> list[np.ndarray]:
    """Associate detections across cameras and return fused 3D points.

    Strategy: for every camera pair, match rays via least-cost assignment using
    the closest-approach distance between rays as cost; accept matches under
    ``max_ray_gap`` (m). Triangulated points from all pairs are then merged when
    they coincide, refining each with every supporting ray.
    """
    cam_names = [n for n in detections if detections[n]]
    raw_points: list[np.ndarray] = []

    for a, b in combinations(cam_names, 2):
        ca, cb = cameras[a], cameras[b]
        det_a, det_b = detections[a], detections[b]
        rays_a = [ca.backproject_ray(d.pixel) for d in det_a]
        rays_b = [cb.backproject_ray(d.pixel) for d in det_b]
        if not rays_a or not rays_b:
            continue
        cost = np.zeros((len(rays_a), len(rays_b)))
        pts = {}
        for i, (oa, da) in enumerate(rays_a):
            for j, (ob, db) in enumerate(rays_b):
                p = geo.triangulate_rays(np.stack([oa, ob]), np.stack([da, db]))
                gap = _ray_point_gap(oa, da, p) + _ray_point_gap(ob, db, p)
                cost[i, j] = gap
                pts[(i, j)] = p
        rows, cols = linear_sum_assignment(cost)
        for i, j in zip(rows, cols):
            if cost[i, j] <= max_ray_gap:
                raw_points.append(pts[(i, j)])

    if not raw_points:
        # Fall back to single-camera: cannot get depth; skip (no measurement).
        return []
    return _merge_points(raw_points, tol=0.2)


def _ray_point_gap(origin: np.ndarray, direction: np.ndarray, point: np.ndarray) -> float:
    """Perpendicular distance from ``point`` to the ray (origin, unit dir)."""
    d = geo.normalize(direction)
    v = point - origin
    return float(np.linalg.norm(v - np.dot(v, d) * d))


def _merge_points(points: list[np.ndarray], tol: float) -> list[np.ndarray]:
    merged: list[list[np.ndarray]] = []
    for p in points:
        for cluster in merged:
            if np.linalg.norm(cluster[0] - p) < tol:
                cluster.append(p)
                break
        else:
            merged.append([p])
    return [np.mean(c, axis=0) for c in merged]


class KalmanFilter3D:
    """Constant-velocity Kalman filter; state = [x, y, z, vx, vy, vz]."""

    def __init__(self, pos: np.ndarray, dt: float,
                 process_std: float = 2.0, meas_std: float = 0.05):
        self.dt = dt
        self.x = np.concatenate([np.asarray(pos, dtype=float), np.zeros(3)])
        self.P = np.diag([0.1, 0.1, 0.1, 1.0, 1.0, 1.0])
        self.q = process_std
        self.R = np.eye(3) * meas_std ** 2
        self.H = np.zeros((3, 6))
        self.H[:3, :3] = np.eye(3)

    def _F(self) -> np.ndarray:
        F = np.eye(6)
        F[:3, 3:] = np.eye(3) * self.dt
        return F

    def _Q(self) -> np.ndarray:
        dt = self.dt
        q = self.q ** 2
        # white-noise acceleration model
        Q = np.zeros((6, 6))
        Q[:3, :3] = np.eye(3) * (dt ** 4) / 4 * q
        Q[:3, 3:] = np.eye(3) * (dt ** 3) / 2 * q
        Q[3:, :3] = np.eye(3) * (dt ** 3) / 2 * q
        Q[3:, 3:] = np.eye(3) * (dt ** 2) * q
        return Q

    def predict(self) -> None:
        F = self._F()
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self._Q()

    def update(self, z: np.ndarray) -> None:
        y = np.asarray(z, dtype=float) - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ self.H) @ self.P

    @property
    def pos(self) -> np.ndarray:
        return self.x[:3].copy()

    @property
    def vel(self) -> np.ndarray:
        return self.x[3:].copy()

    def predict_pos(self, horizon: float) -> np.ndarray:
        """Extrapolated position ``horizon`` seconds ahead (no covariance update)."""
        return self.pos + self.vel * horizon


@dataclass
class Track:
    track_id: int
    kf: KalmanFilter3D
    hits: int = 1
    misses: int = 0
    age: int = 0
    locked: bool = False       # radar contributed to the latest fix ("RADAR LOCK")

    @property
    def pos(self) -> np.ndarray:
        return self.kf.pos

    @property
    def vel(self) -> np.ndarray:
        return self.kf.vel

    @property
    def confirmed(self) -> bool:
        return self.hits >= 3


class Tracker:
    """Nearest-neighbour multi-target tracker over 3D measurements."""

    def __init__(self, dt: float, gate: float = 0.5,
                 max_misses: int = 15, process_std: float = 2.0):
        self.dt = dt
        self.gate = gate
        self.max_misses = max_misses
        self.process_std = process_std
        self.tracks: list[Track] = []
        self._next_id = 0

    def step(self, measurements: list[np.ndarray]) -> list[Track]:
        for t in self.tracks:
            t.kf.predict()
            t.age += 1

        unmatched = set(range(len(measurements)))
        if self.tracks and measurements:
            cost = np.full((len(self.tracks), len(measurements)), 1e6)
            for i, t in enumerate(self.tracks):
                for j, z in enumerate(measurements):
                    d = np.linalg.norm(t.pos - z)
                    if d <= self.gate:
                        cost[i, j] = d
            rows, cols = linear_sum_assignment(cost)
            for i, j in zip(rows, cols):
                if cost[i, j] <= self.gate:
                    self.tracks[i].kf.update(measurements[j])
                    self.tracks[i].hits += 1
                    self.tracks[i].misses = 0
                    unmatched.discard(j)
                else:
                    self.tracks[i].misses += 1
            matched_track_rows = {i for i, j in zip(rows, cols) if cost[i, j] <= self.gate}
            for i, t in enumerate(self.tracks):
                if i not in matched_track_rows:
                    t.misses += 1
        else:
            for t in self.tracks:
                t.misses += 1

        for j in unmatched:
            self.tracks.append(Track(
                track_id=self._next_id,
                kf=KalmanFilter3D(measurements[j], self.dt, process_std=self.process_std),
            ))
            self._next_id += 1

        self.tracks = [t for t in self.tracks if t.misses <= self.max_misses]
        return self.tracks
