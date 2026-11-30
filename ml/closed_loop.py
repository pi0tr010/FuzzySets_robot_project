"""Closed-loop test: the robot drives the maze with each controller in turn.

    python3 -m ml.closed_loop            # seeds 1..20, 900 s limit

tsk   - hand-designed fuzzy controller (the expert the models learned from)
anfis - trained ANFIS (default firmware build)
mlp   - trained MLP

Writes results/closed_loop.md, results/closed_loop.json, results/figures/closed_loop_paths.png.
"""
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ml import simrun
from sim.world import World

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
CONTROLLERS = ["tsk", "anfis", "mlp"]
SEEDS = list(range(1, 21))
DURATION_S = 900.0


def _job(args):
    controller, binary, seed = args
    r = simrun.run(Path(binary), seed, DURATION_S)
    return controller, r.seed, r.reached, r.goal_time_s, r.collisions, r.trail


def plot_paths(results, path):
    world = World.load(simrun.DEFAULT_MAP)
    walls = np.array([[world.is_wall(i, j) for i in range(world.width)] for j in range(world.height)])
    w, h = world.size_m
    fig, axes = plt.subplots(1, len(CONTROLLERS), figsize=(5.2 * len(CONTROLLERS), 5.2 * h / w + .6))
    for ax, ctrl in zip(np.atleast_1d(axes), CONTROLLERS):
        ax.imshow(walls, origin="lower", extent=[0, w, 0, h], cmap="Greys", vmin=0, vmax=1.4)
        for k, r in enumerate(results[ctrl]):
            t = np.array(r["trail"])
            ax.plot(t[:, 0], t[:, 1], lw=.8, alpha=.7, color=plt.cm.tab10(k % 10))
        gx, gy = world.goal
        ax.add_patch(plt.Rectangle((gx * world.cell, gy * world.cell), world.cell, world.cell,
                                   color="lime", alpha=.6))
        ax.plot(world.start.x, world.start.y, "ro", ms=5)
        reached = sum(r["reached"] for r in results[ctrl])
        ax.set_title(f"{ctrl.upper()}: cel {reached}/{len(results[ctrl])}")
        ax.set_xticks([]); ax.set_yticks([])
    fig.tight_layout(); fig.savefig(path, dpi=120); plt.close(fig)


def main(controllers):
    binaries = {c: str(simrun.build(c, f"eval_{c}")) for c in controllers}
    jobs = [(c, binaries[c], s) for c in controllers for s in SEEDS]
    results = {c: [] for c in controllers}
    with Pool() as pool:
        for c, seed, reached, t, coll, trail in pool.imap(_job, jobs):
            print(f"{c:5s} seed {seed:2d}: {'goal at %6.1f s' % t if reached else 'no goal      '}"
                  f"  collisions {coll}", flush=True)
            results[c].append(dict(seed=seed, reached=reached, goal_time_s=t, collisions=coll,
                                   trail=trail))

    lines = ["# Test w pętli zamkniętej (symulator)\n",
             f"Seedy {SEEDS[0]}-{SEEDS[-1]} (szum czujników / silników), limit {DURATION_S:.0f} s czasu symulacji. "
             "Wygenerowane przez `python3 -m ml.closed_loop`.\n",
             "| sterownik | dotarł do celu | czas do celu [s] śr. (min-max) | kolizje (suma) |",
             "|---|---|---|---|"]
    for c in controllers:
        rs = results[c]
        times = [r["goal_time_s"] for r in rs if r["reached"]]
        tstr = f"{np.mean(times):.1f} ({min(times):.1f}-{max(times):.1f})" if times else "-"
        lines.append(f"| {c.upper()} | {len(times)}/{len(rs)} | {tstr} | {sum(r['collisions'] for r in rs)} |")
    lines.append("\nSzczegóły:\n")
    lines.append("| seed | " + " | ".join(c.upper() for c in controllers) + " |")
    lines.append("|---" * (len(controllers) + 1) + "|")
    for k, seed in enumerate(SEEDS):
        cells = []
        for c in controllers:
            r = results[c][k]
            cells.append(f"{r['goal_time_s']:.1f} s" if r["reached"] else "brak")
        lines.append(f"| {seed} | " + " | ".join(cells) + " |")
    if set(CONTROLLERS) <= set(controllers):
        plot_paths(results, RESULTS / "figures" / "closed_loop_paths.png")
        lines.append("\n![trajektorie](figures/closed_loop_paths.png)\n")

    RESULTS.mkdir(exist_ok=True)
    (RESULTS / "closed_loop.md").write_text("\n".join(lines), encoding="utf-8")
    (RESULTS / "closed_loop.json").write_text(json.dumps(
        {c: [{k: v for k, v in r.items() if k != "trail"} for r in rs] for c, rs in results.items()},
        indent=2))
    print("\n".join(lines[2:]))
    failed = [c for c in controllers if c != "mlp" and not all(r["reached"] for r in results[c])]
    if "anfis" in failed:
        raise SystemExit("ANFIS controller did not reach the goal on every seed")


if __name__ == "__main__":
    main(sys.argv[1:] or CONTROLLERS)
