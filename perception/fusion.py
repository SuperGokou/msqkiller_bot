"""Camera + radar heterogeneous sensor fusion (the data-link spatial model).

Each sensor is partial:

* a **camera** measures a *bearing* (a ray) — precise in angle, no range;
* a **radar** measures *range + Doppler* precisely but *angle* coarsely.

Fusing them in information form yields a tight 3D fix where neither sensor alone
could: cameras kill the transverse (angular) error, radars kill the range error.
This is what lets the system build and quantify a 3D spatial model of every
target — and gives the "radar lock" used to authorise a laser shot.

Pipeline per tick:
  1. seed candidate points (each radar return is a 3D point; each camera pair
     triangulates) and cluster them into per-target groups;
  2. for each group, gather the supporting camera rays + radar returns and fuse
     them in information form into one refined 3D measurement, flagged as
     radar-locked when any radar contributed.

The fused measurements feed the existing :class:`~perception.tracking.Tracker`.
"""
from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations

import numpy as np

from sim import geometry as geo
from sim.sensors import Camera, Detection, Radar, RadarDetection

# Information weights (inverse variances). Camera angle is precise; radar range
# is precise; radar angle is deliberately weak so cameras dominate the bearing.
W_CAM = 1.0
W_RADAR_RANGE = 6.0
W_RADAR_ANGLE = 0.12


@dataclass
class FusedMeasurement:
    pos: np.ndarray            # fused 3D position
    locked: bool               # radar contributed -> "RADAR LOCK"
    n_cam: int
    n_radar: int
    range_rate: float          # mean radial velocity from supporting radars (NaN if none)


def camera_rays(cameras: dict[str, Camera],
                cam_dets: dict[str, list[Detection]]) -> list[tuple[np.ndarray, np.ndarray]]:
    rays: list[tuple[np.ndarray, np.ndarray]] = []
    for name, dets in cam_dets.items():
        cam = cameras.get(name)
        if cam is None:
            continue
        for d in dets:
            rays.append(cam.backproject_ray(d.pixel))
    return rays


def _ray_gap(origin: np.ndarray, direction: np.ndarray, point: np.ndarray) -> float:
    d = geo.normalize(direction)
    v = point - origin
    return float(np.linalg.norm(v - np.dot(v, d) * d))


def _seed_points(cameras: dict[str, Camera], cam_dets: dict[str, list[Detection]],
                 radar_dets: list[RadarDetection], max_ray_gap: float) -> list[np.ndarray]:
    """Coarse 3D candidates: each radar return + every camera-pair triangulation."""
    pts: list[np.ndarray] = [r.point for r in radar_dets]
    names = [n for n in cam_dets if cam_dets[n]]
    for a, b in combinations(names, 2):
        ca, cb = cameras[a], cameras[b]
        for da in cam_dets[a]:
            oa, dira = ca.backproject_ray(da.pixel)
            for db in cam_dets[b]:
                ob, dirb = cb.backproject_ray(db.pixel)
                p = geo.triangulate_rays(np.stack([oa, ob]), np.stack([dira, dirb]))
                if _ray_gap(oa, dira, p) + _ray_gap(ob, dirb, p) <= max_ray_gap:
                    pts.append(p)
    return pts


def _cluster(points: list[np.ndarray], tol: float) -> list[np.ndarray]:
    clusters: list[list[np.ndarray]] = []
    for p in points:
        for c in clusters:
            if np.linalg.norm(c[0] - p) < tol:
                c.append(p)
                break
        else:
            clusters.append([p])
    return [np.mean(c, axis=0) for c in clusters]


def fuse_point(cam_rays: list[tuple[np.ndarray, np.ndarray]],
               radar_dets: list[RadarDetection]) -> np.ndarray | None:
    """Information-form fusion of camera bearings + radar returns into one 3D point.

    Camera ray contributes ``W_CAM * (I - d dᵀ)`` (transverse to the bearing).
    Radar return contributes an anisotropic term: strong along the line of sight
    (range), weak across it (coarse angle), anchored at the radar's 3D point.
    """
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for o, d in cam_rays:
        d = geo.normalize(d)
        P = np.eye(3) - np.outer(d, d)
        A += W_CAM * P
        b += W_CAM * P @ o
    for r in radar_dets:
        u = r.los
        p = r.point
        info = W_RADAR_RANGE * np.outer(u, u) + W_RADAR_ANGLE * (np.eye(3) - np.outer(u, u))
        A += info
        b += info @ p
    if np.linalg.cond(A) > 1e10:        # under-determined (e.g. one camera, no radar)
        return None
    return np.linalg.solve(A, b)


def fuse(cameras: dict[str, Camera], radars: dict[str, Radar],
         cam_dets: dict[str, list[Detection]], radar_dets: dict[str, list[RadarDetection]],
         gate: float = 0.35, cluster_tol: float = 0.25,
         max_ray_gap: float = 0.18) -> list[FusedMeasurement]:
    """Fuse all camera + radar detections this tick into per-target 3D measurements."""
    all_radar = [d for ds in radar_dets.values() for d in ds]
    seeds = _seed_points(cameras, cam_dets, all_radar, max_ray_gap)
    if not seeds:
        return []
    centroids = _cluster(seeds, cluster_tol)

    out: list[FusedMeasurement] = []
    for c in centroids:
        rays = [(o, d) for (o, d) in camera_rays(cameras, cam_dets)
                if _ray_gap(o, d, c) <= gate]
        rads = [r for r in all_radar if np.linalg.norm(r.point - c) <= gate]
        fused = fuse_point(rays, rads)
        if fused is None:
            fused = c                    # fall back to the seed centroid
        rr = float(np.mean([r.range_rate for r in rads])) if rads else float("nan")
        out.append(FusedMeasurement(pos=fused, locked=bool(rads),
                                    n_cam=len(rays), n_radar=len(rads), range_rate=rr))
    return out
