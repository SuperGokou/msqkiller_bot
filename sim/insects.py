"""Insect flight models (mosquito / fly / cockroach).

Each insect is a point mass with a stochastic, species-specific flight model:

* mosquito  — slow, hovering, Levy-flight-like random reorientation, airborne.
* fly       — fast, sharp folded turns ("zig-zag"), airborne.
* cockroach — floor-bound bursts, high horizontal speed, z ~ 0.

These are deliberately simple but capture the kinematic signatures the
data-link / tracker has to cope with. Wingbeat frequency is carried as metadata
for the future wingbeat-classification feature (M3).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .world import World

# species -> (cruise speed m/s, accel std m/s^2, reorient rate Hz, z preference, wingbeat Hz)
SPECIES_PARAMS = {
    "mosquito":  dict(cruise=0.4, accel_std=1.2, reorient=1.5, z_pref=None, wingbeat=550.0),
    "fly":       dict(cruise=1.4, accel_std=6.0, reorient=4.0, z_pref=None, wingbeat=200.0),
    "cockroach": dict(cruise=0.8, accel_std=4.0, reorient=3.0, z_pref=0.03, wingbeat=0.0),
}


@dataclass
class Insect:
    species: str
    pos: np.ndarray
    vel: np.ndarray
    alive: bool = True
    wingbeat: float = 0.0
    _target_dir: np.ndarray = field(default=None, repr=False)

    @property
    def params(self) -> dict:
        return SPECIES_PARAMS[self.species]

    def step(self, world: World) -> None:
        """Advance one physics tick with the species flight model."""
        if not self.alive:
            return
        p = self.params
        dt = world.dt
        rng = world.rng

        # Occasionally pick a new desired heading (Levy-ish: Poisson reorientation).
        if self._target_dir is None or rng.random() < p["reorient"] * dt:
            d = rng.normal(size=3)
            if p["z_pref"] is not None:           # floor crawler: stay horizontal
                d[2] = 0.0
            n = np.linalg.norm(d)
            self._target_dir = d / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])

        # Steer velocity toward cruise*target_dir, plus random accel (OU-like).
        desired = self._target_dir * p["cruise"]
        accel = 4.0 * (desired - self.vel) + p["accel_std"] * rng.normal(size=3)
        if p["z_pref"] is not None:
            accel[2] += 30.0 * (p["z_pref"] - self.pos[2])  # pin to floor
        self.vel = self.vel + accel * dt

        # Clamp speed to a species-plausible envelope.
        speed = np.linalg.norm(self.vel)
        vmax = p["cruise"] * 2.5
        if speed > vmax:
            self.vel *= vmax / speed

        new_pos = self.pos + self.vel * dt

        # Reflect off walls.
        lo, hi = np.full(3, 0.02), world.bounds - 0.02
        for k in range(3):
            if new_pos[k] < lo[k]:
                new_pos[k] = lo[k]
                self.vel[k] = abs(self.vel[k])
                self._target_dir = None
            elif new_pos[k] > hi[k]:
                new_pos[k] = hi[k]
                self.vel[k] = -abs(self.vel[k])
                self._target_dir = None
        self.pos = new_pos

    def kill(self) -> None:
        self.alive = False
        self.vel = np.zeros(3)


def spawn_insects(specs: list[dict], world: World) -> list[Insect]:
    """Create insects from a config list of ``{species, count}`` dicts."""
    insects: list[Insect] = []
    for spec in specs:
        species = spec["species"]
        params = SPECIES_PARAMS[species]
        for _ in range(int(spec["count"])):
            pos = world.rng.uniform(0.3, 1.0) * world.bounds
            pos = world.clamp_inside(pos)
            if params["z_pref"] is not None:
                pos[2] = params["z_pref"]
            vel = world.rng.normal(scale=params["cruise"], size=3)
            insects.append(Insect(species=species, pos=pos, vel=vel,
                                  wingbeat=params["wingbeat"]))
    return insects
