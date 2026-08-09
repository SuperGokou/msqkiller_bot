"""Render a recorded rollout as a 3D animation (GIF/MP4) or static trajectory plot.

Headless-safe: forces the Agg backend when only saving to a file.
"""
from __future__ import annotations

import numpy as np

SPECIES_COLOR = {"mosquito": "#2ca7e0", "fly": "#e0902c", "cockroach": "#8b5a2b"}


def _setup(save_path: str | None, show: bool):
    import matplotlib
    if save_path and not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def render(history: list[dict], bounds, cameras, emitters,
           save_path: str | None = None, show: bool = False, fps: int = 30,
           radars=None):
    """Animate a rollout.

    ``history`` frames carry ``{insects, cameras, radars, emitters, tracks, locks}``.
    """
    plt = _setup(save_path, show)
    from matplotlib.animation import FuncAnimation, PillowWriter

    radars = radars or []
    bounds = np.asarray(bounds, dtype=float)
    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(111, projection="3d")

    def draw_static():
        for c in cameras:
            ax.scatter(*c.pos, c="#3498db", marker="^", s=55)
            ax.text(*c.pos, f" {c.name}", fontsize=6.5, color="#3498db")
        for r in radars:
            ax.scatter(*r.pos, c="#f1c40f", marker="D", s=55)
            ax.text(*r.pos, f" {r.name}", fontsize=6.5, color="#b7950b")
        for e in emitters:
            ax.scatter(*e.pos, c="#c0392b", marker="s", s=70)
            ax.text(*e.pos, f" {e.name}", fontsize=6.5, color="#c0392b")

    def update(idx):
        ax.clear()
        ax.set_xlim(0, bounds[0]); ax.set_ylim(0, bounds[1]); ax.set_zlim(0, bounds[2])
        ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
        frame = history[idx]
        ax.set_title(f"data-link sim  t={frame['time']:.2f}s  "
                     f"kills={frame['kills_total']}  live={frame['live']}")
        draw_static()
        for ins in frame["insects"]:
            if ins["alive"]:
                ax.scatter(*ins["pos"], c=SPECIES_COLOR.get(ins["species"], "#999"),
                           s=30, depthshade=True)
            else:
                ax.scatter(*ins["pos"], c="#bbb", marker="x", s=25)
        locks = frame.get("locks", [])
        for k, t in enumerate(frame.get("tracks", [])):
            locked = locks[k] if k < len(locks) else False
            ax.scatter(*t, facecolors="none",
                       edgecolors="#e74c3c" if locked else "#27ae60",
                       s=100, linewidths=1.3)
        for em in frame["emitters"]:
            if em["firing"]:
                end = em["pos"] + np.asarray(em["aim_dir"]) * em.get("length", 2.0)
                ax.plot(*zip(em["pos"], end), c="#e74c3c", lw=1.6, alpha=0.9)
        return []

    anim = FuncAnimation(fig, update, frames=len(history), interval=1000 / fps, blit=False)

    if save_path:
        if save_path.endswith(".gif"):
            anim.save(save_path, writer=PillowWriter(fps=fps))
        else:
            anim.save(save_path, fps=fps)
        print(f"[viz] saved {save_path}")
    if show:
        plt.show()
    plt.close(fig)
    return save_path
