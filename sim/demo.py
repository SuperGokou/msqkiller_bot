"""Runnable demo: multi-sensor fusion + nearest-laser baseline vs the sim.

    python -m sim.demo                       # headless metrics
    python -m sim.demo --viz runs/demo.gif   # save a 3D animation
    python -m sim.demo --export site/assets/sim_run.json   # trajectory for WebGL

Reports kills, per-laser attribution, radar-lock rate and the quantified 3D
localization accuracy of the camera+radar spatial model.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from collections import Counter
from pathlib import Path

import numpy as np
import yaml

from rl.baseline_greedy import GreedyController
from sim import geometry as geo
from sim.env import DataLinkEnv

DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "configs" / "default.yaml"


def load_config(path: str | os.PathLike) -> dict:
    with open(path, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _nearest_true_error(track_pos: np.ndarray, info: dict) -> float | None:
    live = [i["pos"] for i in info["insects"] if i["alive"]]
    if not live:
        return None
    return float(min(np.linalg.norm(p - track_pos) for p in live))


def run_episode(config: dict, seed: int = 0, max_steps: int | None = None,
                record: bool = False) -> dict:
    env = DataLinkEnv(config, seed=seed)
    controller = GreedyController(
        env.cameras, env.radars, env.emitters, env.world.dt,
        reaim_iterations=config.get("baseline", {}).get("reaim_iterations", 2))
    obs, info = env.reset(seed=seed)
    n_targets = len(info["insects"])
    steps_cap = max_steps if max_steps is not None else env.max_steps

    alive_prev = [True] * n_targets
    kill_times: list[float] = []
    kills_by_laser: Counter = Counter()
    loc_errors: list[float] = []
    lock_hits = lock_total = 0
    history: list[dict] = []
    t0 = time.perf_counter()

    for _ in range(steps_cap):
        actions, tracks = controller.act(obs)
        obs, reward, terminated, truncated, info = env.step(actions)

        for i, ins in enumerate(info["insects"]):
            if alive_prev[i] and not ins["alive"]:
                kill_times.append(info["time"])
            alive_prev[i] = ins["alive"]
        for ev in info["kill_events"]:
            kills_by_laser[ev["emitter"]] += 1

        for t in tracks:
            if not t.confirmed:
                continue
            lock_total += 1
            lock_hits += int(t.locked)
            err = _nearest_true_error(t.pos, info)
            if err is not None and err < 0.5:      # gate out mis-associations
                loc_errors.append(err)

        if record:
            history.append(_frame(info, actions, tracks, env))
        if terminated:
            break

    wall = time.perf_counter() - t0
    kills = info["kills_total"]
    return dict(
        n_targets=n_targets, kills=kills,
        kill_rate=kills / n_targets if n_targets else 0.0,
        kill_times=kill_times,
        mean_time_to_kill=float(np.mean(kill_times)) if kill_times else None,
        kills_by_laser=dict(kills_by_laser),
        loc_rms_cm=float(np.sqrt(np.mean(np.square(loc_errors))) * 100) if loc_errors else None,
        lock_rate=lock_hits / lock_total if lock_total else 0.0,
        n_cameras=len(env.cameras), n_radars=len(env.radars), n_emitters=len(env.emitters),
        sim_time=info["time"], steps=info["step"],
        steps_per_s=info["step"] / wall if wall > 0 else float("inf"),
        history=history,
    )


def _frame(info: dict, actions: dict, tracks, env) -> dict:
    live_pts = [i["pos"] for i in info["insects"] if i["alive"]]
    emitters = []
    for e_state, e in zip(info["emitters"], env.emitters):
        aim_dir = geo.az_el_to_dir(e_state["az"], e_state["el"])
        tgt = actions.get(e_state["name"], {}).get("target_pos")
        length = (float(np.linalg.norm(np.asarray(tgt) - e.pos)) if tgt is not None
                  else min((np.linalg.norm(p - e.pos) for p in live_pts), default=2.0))
        emitters.append(dict(name=e_state["name"], pos=e_state["pos"], aim_dir=aim_dir,
                             firing=e_state["firing"], length=float(length),
                             target=(np.asarray(tgt) if tgt is not None else None)))
    return dict(
        time=info["time"], kills_total=info["kills_total"],
        live=sum(1 for i in info["insects"] if i["alive"]),
        insects=[dict(species=i["species"], pos=i["pos"], alive=i["alive"]) for i in info["insects"]],
        cameras=info["cameras"], radars=info["radars"], emitters=emitters,
        tracks=[t.pos for t in tracks if t.confirmed],
        locks=[bool(t.locked) for t in tracks if t.confirmed],
        kill_events=info["kill_events"],
    )


def export_run(config: dict, seed: int, path: str) -> dict:
    """Write a compact JSON trajectory of a full run for the WebGL viewer."""
    m = run_episode(config, seed=seed, record=True)
    species = [i["species"] for i in m["history"][0]["insects"]] if m["history"] else []

    def vec(v):
        return [round(float(x), 4) for x in np.asarray(v)]

    frames = []
    for f in m["history"]:
        frames.append(dict(
            t=round(f["time"], 3),
            ins=[dict(p=vec(i["pos"]), a=int(i["alive"])) for i in f["insects"]],
            las=[dict(n=e["name"], p=vec(e["pos"]),
                      d=vec(e["aim_dir"]), on=bool(e["firing"]), L=round(e["length"], 3),
                      tg=(vec(e["target"]) if e["target"] is not None else None))
                 for e in f["emitters"]],
            trk=[vec(p) for p in f["tracks"]],
            lk=[int(b) for b in f["locks"]],
            kx=[dict(n=k["emitter"], p=vec(k["pos"])) for k in f["kill_events"]],
        ))
    doc = dict(
        bounds=vec(config["world"]["bounds"]), dt=config["world"]["dt"], species=species,
        cameras=[dict(n=c["name"], p=vec(c["pos"])) for c in m["history"][0]["cameras"]] if m["history"] else [],
        radars=[dict(n=r["name"], p=vec(r["pos"]), b=vec(r["boresight"]), fov=r["fov"])
                for r in m["history"][0]["radars"]] if m["history"] else [],
        emitters=[dict(n=e["name"], p=vec(e["pos"])) for e in m["history"][0]["emitters"]] if m["history"] else [],
        frames=frames,
    )
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(doc, fh, separators=(",", ":"))
    return m


def _print_metrics(m: dict) -> None:
    print("=" * 58)
    print(" MULTI-SENSOR FUSION BASELINE - data-link laser anti-mosquito")
    print("=" * 58)
    print(f" sensors           : {m['n_cameras']} cameras + {m['n_radars']} radars  ->  {m['n_emitters']} lasers")
    print(f" targets / kills    : {m['n_targets']} / {m['kills']}  ({m['kill_rate']*100:.0f}%)")
    ttk = m["mean_time_to_kill"]
    print(" mean time-to-kill  : " + (f"{ttk:.2f}s" if ttk is not None else "n/a"))
    if m["kills_by_laser"]:
        by = ", ".join(f"{k}:{v}" for k, v in sorted(m["kills_by_laser"].items()))
        print(f" kills by laser     : {by}   (nearest-gun engages)")
    rms = m["loc_rms_cm"]
    print(" 3D localization    : " + (f"{rms:.1f} cm RMS  (camera+radar fused)" if rms is not None else "n/a"))
    print(f" radar lock rate    : {m['lock_rate']*100:.0f}% of confirmed-track time")
    print(f" sim time / steps   : {m['sim_time']:.1f}s / {m['steps']} steps   @ {m['steps_per_s']:.0f} steps/s")
    print("=" * 58)


def main() -> None:
    ap = argparse.ArgumentParser(description="multi-sensor fusion sim demo")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--steps", type=int, default=None)
    ap.add_argument("--viz", default=None, help="save 3D animation (.gif/.mp4)")
    ap.add_argument("--export", default=None, help="write WebGL trajectory JSON")
    ap.add_argument("--insects", type=int, default=None,
                    help="override scenario with N mosquitoes + 2 flies (for richer exports)")
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()

    config = load_config(args.config)
    if args.insects:
        config = {**config, "insects": [
            dict(species="mosquito", count=args.insects),
            dict(species="fly", count=2)]}

    if args.export:
        m = export_run(config, args.seed, args.export)
        _print_metrics(m)
        print(f" exported          : {args.export}  ({len(m['history'])} frames)")
        return

    record = bool(args.viz or args.show)
    m = run_episode(config, seed=args.seed, max_steps=args.steps, record=record)
    _print_metrics(m)

    if record:
        from viz.render3d import render
        if args.viz:
            Path(args.viz).parent.mkdir(parents=True, exist_ok=True)
        env_for_nodes = DataLinkEnv(config, seed=args.seed)
        render(m["history"], config["world"]["bounds"], env_for_nodes.cameras,
               env_for_nodes.emitters, save_path=args.viz, show=args.show,
               radars=env_for_nodes.radars)


if __name__ == "__main__":
    main()
