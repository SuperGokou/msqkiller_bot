"""Sensor and effector node models.

Camera  — pinhole projection with FOV gating, pixel noise and miss probability.
Emitter — 2-axis gimbal (rate-limited slew) carrying a <5mW indicator laser.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import geometry as geo
from .world import World


@dataclass
class Detection:
    """A 2D pixel observation from one camera (no target identity attached)."""
    cam_name: str
    pixel: np.ndarray          # (2,) [u, v]


@dataclass
class Camera:
    name: str
    pos: np.ndarray
    R: np.ndarray              # world -> camera rotation
    fx: float
    fy: float
    width: int
    height: int
    pixel_noise: float = 1.0
    max_range: float = 8.0
    miss_prob: float = 0.0

    @classmethod
    def from_config(cls, cfg: dict) -> "Camera":
        pos = np.asarray(cfg["pos"], dtype=float)
        R = geo.look_at_rotation(pos, np.asarray(cfg["look_at"], dtype=float))
        return cls(
            name=cfg["name"], pos=pos, R=R,
            fx=float(cfg["fx"]), fy=float(cfg["fy"]),
            width=int(cfg["width"]), height=int(cfg["height"]),
            pixel_noise=float(cfg.get("pixel_noise", 1.0)),
            max_range=float(cfg.get("max_range", 8.0)),
            miss_prob=float(cfg.get("miss_prob", 0.0)),
        )

    @property
    def cx(self) -> float:
        return self.width / 2.0

    @property
    def cy(self) -> float:
        return self.height / 2.0

    def project(self, point: np.ndarray) -> np.ndarray | None:
        """World point -> pixel, or None if not visible (behind / out of frame / too far)."""
        rel = np.asarray(point, dtype=float) - self.pos
        p_cam = self.R @ rel
        if p_cam[2] <= 1e-6:                       # behind the camera
            return None
        if np.linalg.norm(rel) > self.max_range:
            return None
        u = self.fx * p_cam[0] / p_cam[2] + self.cx
        v = self.fy * p_cam[1] / p_cam[2] + self.cy
        if not (0.0 <= u < self.width and 0.0 <= v < self.height):
            return None
        return np.array([u, v])

    def observe(self, point: np.ndarray, rng: np.random.Generator) -> Detection | None:
        """Noisy detection of a world point, honouring miss probability."""
        pix = self.project(point)
        if pix is None:
            return None
        if rng.random() < self.miss_prob:
            return None
        pix = pix + rng.normal(scale=self.pixel_noise, size=2)
        return Detection(cam_name=self.name, pixel=pix)

    def backproject_ray(self, pixel: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Pixel -> (origin, unit direction) world-space ray."""
        u, v = float(pixel[0]), float(pixel[1])
        d_cam = np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        d_world = geo.normalize(self.R.T @ d_cam)
        return self.pos.copy(), d_world


@dataclass
class Emitter:
    name: str
    pos: np.ndarray
    slew_rate: float            # rad/s
    beam_half_angle: float      # rad — "on target" cone
    dwell_time: float           # s spot must remain on target to score a hit
    max_range: float = 8.0
    az: float = 0.0
    el: float = 0.0
    firing: bool = False
    _dwell: float = field(default=0.0, repr=False)

    @classmethod
    def from_config(cls, cfg: dict) -> "Emitter":
        return cls(
            name=cfg["name"], pos=np.asarray(cfg["pos"], dtype=float),
            slew_rate=float(cfg["slew_rate"]),
            beam_half_angle=float(cfg["beam_half_angle"]),
            dwell_time=float(cfg["dwell_time"]),
            max_range=float(cfg.get("max_range", 8.0)),
        )

    @property
    def aim_dir(self) -> np.ndarray:
        return geo.az_el_to_dir(self.az, self.el)

    def slew_toward(self, az_cmd: float, el_cmd: float, dt: float) -> None:
        """Rate-limited move toward commanded (az, el)."""
        max_step = self.slew_rate * dt
        d_az = geo.wrap_angle(az_cmd - self.az)
        d_el = el_cmd - self.el
        self.az = geo.wrap_angle(self.az + np.clip(d_az, -max_step, max_step))
        self.el = float(np.clip(self.el + np.clip(d_el, -max_step, max_step),
                                -np.pi / 2, np.pi / 2))

    def aim_error(self, target_pos: np.ndarray) -> float:
        """Angle (rad) between current aim and the line to ``target_pos``."""
        to_target = np.asarray(target_pos, dtype=float) - self.pos
        return geo.angle_between(self.aim_dir, to_target)

    def update_fire(self, target_pos: np.ndarray | None, fire: bool, dt: float) -> bool:
        """Advance dwell accounting. Returns True on the tick a hit is scored."""
        self.firing = bool(fire)
        if not fire or target_pos is None:
            self._dwell = 0.0
            return False
        rel = np.asarray(target_pos, dtype=float) - self.pos
        on_target = (self.aim_error(target_pos) <= self.beam_half_angle
                     and np.linalg.norm(rel) <= self.max_range)
        if not on_target:
            self._dwell = 0.0
            return False
        self._dwell += dt
        if self._dwell >= self.dwell_time:
            self._dwell = 0.0
            return True
        return False


@dataclass
class RadarDetection:
    """A radar return: precise range + Doppler, coarse angle (from one radar)."""
    radar_name: str
    origin: np.ndarray         # radar position (LOS origin)
    rng: float                 # measured slant range (m)
    az: float                  # measured azimuth (rad, world frame)
    el: float                  # measured elevation (rad)
    range_rate: float          # radial velocity (m/s, + = receding)

    @property
    def los(self) -> np.ndarray:
        """Unit line-of-sight direction (world frame)."""
        return geo.az_el_to_dir(self.az, self.el)

    @property
    def point(self) -> np.ndarray:
        """Reconstructed 3D point from range + angle."""
        return self.origin + self.rng * self.los


@dataclass
class Radar:
    """Range/Doppler radar node.

    Complements cameras: a radar measures *range* precisely (and radial
    velocity via Doppler) but *angle* coarsely. A camera measures the bearing
    precisely but gives no range. Fusing the two yields a tight 3D fix — the
    core of the camera+radar spatial-modelling story.
    """
    name: str
    pos: np.ndarray
    boresight: np.ndarray      # unit pointing direction (coverage centre)
    fov: float                 # half-angle coverage cone (rad)
    max_range: float = 8.0
    range_noise: float = 0.02  # m  (good range)
    ang_noise: float = 0.035   # rad (~2deg, coarse angle)
    vel_noise: float = 0.05    # m/s
    miss_prob: float = 0.0

    @classmethod
    def from_config(cls, cfg: dict) -> "Radar":
        pos = np.asarray(cfg["pos"], dtype=float)
        boresight = geo.normalize(np.asarray(cfg["look_at"], dtype=float) - pos)
        return cls(
            name=cfg["name"], pos=pos, boresight=boresight,
            fov=float(cfg.get("fov", 0.7)),
            max_range=float(cfg.get("max_range", 8.0)),
            range_noise=float(cfg.get("range_noise", 0.02)),
            ang_noise=float(cfg.get("ang_noise", 0.035)),
            vel_noise=float(cfg.get("vel_noise", 0.05)),
            miss_prob=float(cfg.get("miss_prob", 0.0)),
        )

    def in_coverage(self, point: np.ndarray) -> bool:
        rel = np.asarray(point, dtype=float) - self.pos
        r = np.linalg.norm(rel)
        if r > self.max_range or r < 1e-6:
            return False
        return geo.angle_between(self.boresight, rel) <= self.fov

    def observe(self, target_pos: np.ndarray, target_vel: np.ndarray,
                rng: np.random.Generator) -> RadarDetection | None:
        """Noisy range/Doppler/angle return for a target, or None if not covered."""
        if not self.in_coverage(target_pos):
            return None
        if rng.random() < self.miss_prob:
            return None
        rel = np.asarray(target_pos, dtype=float) - self.pos
        r = float(np.linalg.norm(rel))
        los = rel / r
        az, el = geo.dir_to_az_el(los)
        range_rate = float(np.dot(np.asarray(target_vel, dtype=float), los))
        return RadarDetection(
            radar_name=self.name, origin=self.pos.copy(),
            rng=r + rng.normal(scale=self.range_noise),
            az=az + rng.normal(scale=self.ang_noise),
            el=el + rng.normal(scale=self.ang_noise),
            range_rate=range_rate + rng.normal(scale=self.vel_noise),
        )


def build_cameras(cfgs: list[dict]) -> list[Camera]:
    return [Camera.from_config(c) for c in cfgs]


def build_radars(cfgs: list[dict]) -> list[Radar]:
    return [Radar.from_config(c) for c in cfgs]


def build_emitters(cfgs: list[dict]) -> list[Emitter]:
    return [Emitter.from_config(c) for c in cfgs]
