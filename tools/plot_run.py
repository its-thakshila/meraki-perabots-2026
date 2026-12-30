"""Plot a test run: Section 1 obstacles + arena walls + the robot's TRUE path.

Reads controllers/arena_judge/judge.log (TRACE line + collisions) and writes
tools/run_plot.png.   Usage:  python tools/plot_run.py
"""

import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib.patches import Rectangle            # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")


def boxes(proto):
    src = open(os.path.join(ROOT, "protos", proto)).read()
    out = []
    for b in src.split("Solid {")[1:]:
        t = re.search(r"translation ([\d.\-]+) ([\d.\-]+) ([\d.\-]+)", b)
        sz = re.search(r"size ([\d.]+) ([\d.]+) ([\d.]+)", b)
        if t and sz and float(sz.group(3)) >= 0.05 and "boundingObject" in b:
            out.append((float(t.group(1)), float(t.group(2)), float(sz.group(1)), float(sz.group(2))))
    return out


def main(obstacles="Obstacles.proto", out_name="run_plot.png", run_dir=None):
    """run_dir: a parallel run's folder (judge.log + s1_map.json there, plot saved there too)."""
    log = open(os.path.join(run_dir or os.path.join(ROOT, "controllers", "arena_judge"), "judge.log")).read()
    m = re.search(r"^TRACE (.*)$", log, re.M)
    pts = [tuple(map(float, p.split(","))) for p in m.group(1).split()] if m else []
    hits = [(float(x), float(y)) for x, y in re.findall(r"COLLISION at \(([\d.\-]+),([\d.\-]+)\)", log)]
    abort = re.search(r"ABORT: (.*)", log)

    fig, ax = plt.subplots(figsize=(13, 7.2))
    for proto, colour in ((obstacles, "#333333"), ("FinalArena.proto", "#9a9a9a")):
        for x, y, sx, sy in boxes(proto):
            ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color=colour))
    if pts:
        t = [p[0] for p in pts]
        sc = ax.scatter([p[1] for p in pts], [p[2] for p in pts], c=t, s=6, cmap="viridis")
        fig.colorbar(sc, ax=ax, label="time (s)")
        ax.plot(pts[0][1], pts[0][2], "go", ms=9, label="start")
        ax.plot(pts[-1][1], pts[-1][2], "rs", ms=9, label="end")
    mp = os.path.join(run_dir or os.path.join(ROOT, "controllers", "perabot_main"), "s1_map.json")
    if os.path.exists(mp):
        import json
        m = json.load(open(mp))
        if m["occupied"]:
            ax.scatter([c[0] for c in m["occupied"]], [c[1] for c in m["occupied"]], s=4, c="red",
                       alpha=0.5, label="robot's map: blocked")
        if m["est_path"]:
            ax.plot([q[0] for q in m["est_path"]], [q[1] for q in m["est_path"]], "-", color="orange",
                    lw=1.5, label="robot's own position estimate")
        if m["route"]:
            ax.plot([q[0] for q in m["route"]], [q[1] for q in m["route"]], "--", color="magenta",
                    lw=1.5, label="planned route (last)")
    if hits:
        ax.scatter([h[0] for h in hits], [h[1] for h in hits], marker="x", c="red", s=40, label="collision")
    ax.plot(0.22, 1.10, "b*", ms=14, label="Section 1 exit")
    ax.set_xlim(-0.05, 2.5)
    ax.set_ylim(-0.05, 1.4)
    ax.set_aspect("equal")
    ax.legend(loc="upper right", fontsize=8)
    ax.set_title(abort.group(1) if abort else "test run")
    out = os.path.join(run_dir or HERE, out_name)
    fig.savefig(out, dpi=90, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    import sys
    main(*sys.argv[1:])
