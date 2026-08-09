"""Greedy multi-sensor / multi-emitter baseline controller.

Pipeline per tick:
  1. fuse all camera bearings + radar returns into per-target 3D measurements
     (the data-link spatial model) and update tracks;
  2. propagate "radar lock" onto each track;
  3. assign every confirmed target to the **nearest available laser** (several
     emitters, the closest free one engages);
  4. aim with a lead-pursuit fire-control solution and fire once radar-locked
     and on target (J-15-style: detect -> radar lock -> lead intercept -> shoot).

Uses only what the real system has: its own sensor calibration and noisy
detections — never the env's ground truth. This is the bar the RL scheduler
(M2) must beat.
"""
from __future__ import annotations

import numpy as np

from perception.fusion import fuse
from perception.tracking import Track, Tracker
from sim import geometry as geo
from sim.sensors import Camera, Emitter, Radar

LOCK_GATE = 0.4   # m — match a radar-locked fused measurement to a track


class GreedyController:
    def __init__(self, cameras: list[Camera], radars: list[Radar],
                 emitters: list[Emitter], dt: float, reaim_iterations: int = 2):
        self.cameras = {c.name: c for c in cameras}
        self.radars = {r.name: r for r in radars}
        self.emitters = emitters
        self.dt = dt
        self.reaim = reaim_iterations
        self.tracker = Tracker(dt)

    def act(self, observation: dict):
        cam_dets = observation.get("cameras", {})
        radar_dets = observation.get("radars", {})

        fused = fuse(self.cameras, self.radars, cam_dets, radar_dets)
        tracks = self.tracker.step([m.pos for m in fused])
        self._apply_locks(tracks, fused)

        actions = {e.name: dict(az=e.az, el=e.el, fire=False) for e in self.emitters}
        confirmed = [t for t in tracks if t.confirmed]
        for target, emitter in self._nearest_assignment(confirmed):
            az, el, aim_pt = self._lead_aim(emitter, target)
            on_target = emitter.aim_error(aim_pt) <= emitter.beam_half_angle * 1.5
            authorised = target.locked or not self.radars   # require radar lock if radars exist
            actions[emitter.name] = dict(az=az, el=el,
                                         fire=on_target and authorised, target_pos=aim_pt)
        return actions, tracks

    def _apply_locks(self, tracks: list[Track], fused) -> None:
        locked_pts = [m.pos for m in fused if m.locked]
        for t in tracks:
            t.locked = any(np.linalg.norm(p - t.pos) <= LOCK_GATE for p in locked_pts)

    def _nearest_assignment(self, targets: list[Track]):
        """Assign each target to the nearest free, in-range emitter (closest fires)."""
        pairs = []
        for t in targets:
            for e in self.emitters:
                d = float(np.linalg.norm(e.pos - t.pos))
                if d <= e.max_range:
                    pairs.append((d, t, e))
        pairs.sort(key=lambda x: x[0])
        used_t: set[int] = set()
        used_e: set[str] = set()
        for _, t, e in pairs:
            if t.track_id in used_t or e.name in used_e:
                continue
            used_t.add(t.track_id)
            used_e.add(e.name)
            yield t, e

    def _lead_aim(self, emitter: Emitter, track: Track):
        """Iterated lead-pursuit: predict where the target will be after slewing."""
        aim_pt = track.pos
        az, el = geo.dir_to_az_el(aim_pt - emitter.pos)
        for _ in range(self.reaim):
            ang = geo.angle_between(emitter.aim_dir, aim_pt - emitter.pos)
            slew_time = ang / max(emitter.slew_rate, 1e-6)
            aim_pt = track.kf.predict_pos(slew_time)
            az, el = geo.dir_to_az_el(aim_pt - emitter.pos)
        return az, el, aim_pt
