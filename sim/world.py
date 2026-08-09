"""World container: bounds, time stepping, and a seeded RNG."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class World:
    bounds: np.ndarray              # (3,) room size [x, y, z], origin at 0
    dt: float = 0.02
    rng: np.random.Generator = field(default_factory=lambda: np.random.default_rng(0))
    time: float = 0.0
    step_idx: int = 0

    @classmethod
    def from_config(cls, cfg: dict, seed: int = 0) -> "World":
        return cls(
            bounds=np.asarray(cfg["bounds"], dtype=float),
            dt=float(cfg.get("dt", 0.02)),
            rng=np.random.default_rng(seed),
        )

    def advance(self) -> None:
        self.time += self.dt
        self.step_idx += 1

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.time = 0.0
        self.step_idx = 0

    def clamp_inside(self, pos: np.ndarray, margin: float = 0.02) -> np.ndarray:
        return np.clip(pos, margin, self.bounds - margin)
