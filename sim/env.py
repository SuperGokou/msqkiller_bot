"""DataLinkEnv — the Tier-1 simulation as a Gym-style environment.

The env owns physics (insects), sensing (cameras), and effectors (emitters).
A controller supplies, per emitter and per tick, a commanded ``(az, el)`` plus a
``fire`` flag. The env slews emitters (rate-limited), resolves laser hits,
advances the insects, and returns per-camera detections plus ground truth (for
evaluation only — controllers must not peek at ground truth).

The Gymnasium dependency is optional: if it is installed we subclass
``gymnasium.Env`` so the same class drops into RL training (M2); otherwise we
fall back to a tiny shim with the same ``reset``/``step`` surface.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import insects as insect_mod
from .sensors import (Detection, RadarDetection, build_cameras, build_emitters,
                      build_radars)
from .world import World

try:  # optional — keeps M0 runnable without the RL stack
    import gymnasium as gym
    _Base = gym.Env
except Exception:  # pragma: no cover - exercised only when gymnasium absent
    class _Base:  # minimal stand-in
        pass


@dataclass
class StepResult:
    detections: dict[str, list[Detection]]   # cam_name -> detections this tick
    kills_this_step: int
    info: dict                               # ground truth + emitter states (eval only)


class DataLinkEnv(_Base):
    """Multi-sensor, multi-emitter anti-mosquito simulation."""

    def __init__(self, config: dict, seed: int = 0):
        self.config = config
        self.world = World.from_config(config["world"], seed=seed)
        self.cameras = build_cameras(config["cameras"])
        self.radars = build_radars(config.get("radars", []))
        self.emitters = build_emitters(config["emitters"])
        self.max_steps = int(config["world"].get("max_steps", 1500))
        self.insects: list[insect_mod.Insect] = []
        self._kills = 0

    # -- Gym API ---------------------------------------------------------
    def reset(self, *, seed: int | None = None, options=None):
        self.world.reset(seed=seed)
        self.insects = insect_mod.spawn_insects(self.config["insects"], self.world)
        self._kills = 0
        for e in self.emitters:
            e.az, e.el, e.firing, e._dwell = 0.0, 0.0, False, 0.0
        obs = self._observe()
        info = self._ground_truth(kills_this_step=0)
        return obs, info

    def step(self, actions: dict[str, dict]):
        """``actions``: emitter_name -> {'az','el','fire'} (target_pos for hit test).

        Each action may carry an optional ``target_pos`` (the controller's current
        estimate) used as the hit-test reference; if omitted the emitter aim line
        is tested against the nearest live insect within the beam cone.
        """
        dt = self.world.dt
        kills = 0
        kill_events: list[dict] = []

        for e in self.emitters:
            act = actions.get(e.name, {})
            az = float(act.get("az", e.az))
            el = float(act.get("el", e.el))
            fire = bool(act.get("fire", False))
            e.slew_toward(az, el, dt)
            target_pos = act.get("target_pos")
            hit_ref = target_pos if target_pos is not None else self._nearest_in_beam(e)
            if e.update_fire(hit_ref, fire, dt):
                victim = self._closest_live_insect(hit_ref)
                if victim is not None and victim.alive:
                    victim.kill()
                    kills += 1
                    kill_events.append(dict(emitter=e.name, species=victim.species,
                                            pos=victim.pos.copy()))

        for ins in self.insects:
            ins.step(self.world)
        self.world.advance()
        self._kills += kills

        obs = self._observe()
        reward = float(kills)                       # base reward; shaped later (M2)
        terminated = all(not i.alive for i in self.insects)
        truncated = self.world.step_idx >= self.max_steps
        info = self._ground_truth(kills_this_step=kills, kill_events=kill_events)
        return obs, reward, terminated, truncated, info

    # -- internals -------------------------------------------------------
    def _observe(self) -> dict[str, dict]:
        """Return both modalities: {'cameras': {name:[Detection]}, 'radars': {name:[RadarDetection]}}."""
        rng = self.world.rng
        cams: dict[str, list[Detection]] = {cam.name: [] for cam in self.cameras}
        for cam in self.cameras:
            for ins in self.insects:
                if not ins.alive:
                    continue
                det = cam.observe(ins.pos, rng)
                if det is not None:
                    cams[cam.name].append(det)
        rads: dict[str, list[RadarDetection]] = {r.name: [] for r in self.radars}
        for r in self.radars:
            for ins in self.insects:
                if not ins.alive:
                    continue
                det = r.observe(ins.pos, ins.vel, rng)
                if det is not None:
                    rads[r.name].append(det)
        return {"cameras": cams, "radars": rads}

    def _closest_live_insect(self, ref: np.ndarray | None):
        if ref is None:
            return None
        live = [i for i in self.insects if i.alive]
        if not live:
            return None
        ref = np.asarray(ref, dtype=float)
        return min(live, key=lambda i: np.linalg.norm(i.pos - ref))

    def _nearest_in_beam(self, emitter):
        """Closest live insect inside the emitter's beam cone (for ground-truth hit test)."""
        best, best_err = None, emitter.beam_half_angle
        for ins in self.insects:
            if not ins.alive:
                continue
            err = emitter.aim_error(ins.pos)
            if err <= best_err:
                best, best_err = ins.pos, err
        return best

    def _ground_truth(self, kills_this_step: int, kill_events: list[dict] | None = None) -> dict:
        return dict(
            time=self.world.time,
            step=self.world.step_idx,
            kills_total=self._kills,
            kills_this_step=kills_this_step,
            kill_events=kill_events or [],
            insects=[dict(species=i.species, pos=i.pos.copy(),
                          vel=i.vel.copy(), alive=i.alive) for i in self.insects],
            cameras=[dict(name=c.name, pos=c.pos.copy()) for c in self.cameras],
            radars=[dict(name=r.name, pos=r.pos.copy(),
                         boresight=r.boresight.copy(), fov=r.fov) for r in self.radars],
            emitters=[dict(name=e.name, pos=e.pos.copy(), az=e.az, el=e.el,
                           firing=e.firing) for e in self.emitters],
        )

    @property
    def live_count(self) -> int:
        return sum(1 for i in self.insects if i.alive)
