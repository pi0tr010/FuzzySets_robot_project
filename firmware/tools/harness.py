"""Batch runs of the robot program in the simulator, no window.

    make -C firmware sim
    python3 firmware/tools/harness.py                 # all scenarios, seed 1
    python3 firmware/tools/harness.py maze33 --seeds 1,2,3 -v --png /tmp/runs

Per run: wall touches, time to the goal (or -), longest stretch with the
robot standing still. -v prints the robot log around every touch.
Runs on Linux (the simulator talks to the robot over pipes with select()),
e.g. inside the project container: docker compose run --rm sim python3 ...
"""
import argparse
import math
import random
import re
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from sim.hardware import Hardware  # noqa: E402
from sim.simulation import Simulation  # noqa: E402
from sim.world import Pose, World  # noqa: E402

ROBOT = ROOT / "firmware" / "build" / "robot_sim"
STEP_US = 250_000
STILL_M = 0.01
GOAL_M = 0.15  # body center this close to the goal cell counts


def maze(cols, rows, corridor_m, cell_m, seed):
    """Perfect maze (one path between any two places), corridors corridor_m
    wide, walls one grid cell thick. Start bottom left facing up, goal top right."""
    k = round(corridor_m / cell_m)
    rng = random.Random(seed)
    w, h = cols * (k + 1) + 1, rows * (k + 1) + 1
    world = World(w, h, cell_m)
    for j in range(h):
        for i in range(w):
            world.set_wall(i, j, i % (k + 1) == 0 or j % (k + 1) == 0)

    def carve(c, r, dc, dr):
        if dc:
            i = (c + (dc > 0)) * (k + 1)
            for j in range(r * (k + 1) + 1, (r + 1) * (k + 1)):
                world.set_wall(i, j, False)
        else:
            j = (r + (dr > 0)) * (k + 1)
            for i in range(c * (k + 1) + 1, (c + 1) * (k + 1)):
                world.set_wall(i, j, False)

    seen = {(0, 0)}
    stack = [(0, 0)]
    while stack:
        c, r = stack[-1]
        nxt = [(dc, dr) for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1))
               if 0 <= c + dc < cols and 0 <= r + dr < rows and (c + dc, r + dr) not in seen]
        if not nxt:
            stack.pop()
            continue
        dc, dr = rng.choice(nxt)
        carve(c, r, dc, dr)
        seen.add((c + dc, r + dr))
        stack.append((c + dc, r + dr))

    mid = (1 + k / 2) * cell_m
    # Face along the open side of the start cell.
    heading = math.pi / 2 if not world.is_wall(1, k + 1) else 0.0
    axle_back = Hardware().chassis.axle_from_front
    x = mid - (axle_back - 0.11) * math.cos(heading)
    y = mid - (axle_back - 0.11) * math.sin(heading)
    world.start = Pose(x, y, heading)
    world.goal = ((cols - 1) * (k + 1) + 1 + k // 2, (rows - 1) * (k + 1) + 1 + k // 2)
    return world


def corridor_turn(corridor_m, cell_m, right):
    """Straight corridor with one 90 deg turn at the end."""
    k = round(corridor_m / cell_m)
    n = round(1.6 / cell_m)
    w = h = n + k + 2
    world = World(w, h, cell_m)
    for j in range(h):
        for i in range(w):
            world.set_wall(i, j, True)
    x0 = 1 if right else w - 1 - k
    for j in range(1, h - 1):
        for i in range(x0, x0 + k):
            world.set_wall(i, j, False)
    for i in range(1, w - 1):
        for j in range(h - 1 - k, h - 1):
            world.set_wall(i, j, False)
    mid = (x0 + k / 2) * cell_m
    world.start = Pose(mid, 0.25, math.pi / 2)
    gx = w - 1 - 2 * k if right else 2 * k
    world.goal = (gx, h - 1 - k // 2)
    return world


def scenarios():
    s = {"demo": lambda seed: World.load(ROOT / "maps" / "demo.json")}
    for name, width, cell in (("maze40", 0.40, 0.05), ("maze40thin", 0.40, 0.02),
                              ("maze33", 0.33, 0.033)):
        s[name] = lambda seed, width=width, cell=cell: maze(4, 4, width, cell, seed)
    s["turn_right40"] = lambda seed: corridor_turn(0.40, 0.05, True)
    s["turn_left40"] = lambda seed: corridor_turn(0.40, 0.05, False)
    s["turn_right33"] = lambda seed: corridor_turn(0.33, 0.033, True)
    return s


def run(world, robot, seed, seconds, verbose, dump=False):
    sim = Simulation(world, Hardware(), [str(robot)], seed=seed)
    dumped = None
    last = (sim.robot.x, sim.robot.y)
    still_from = 0
    worst_still = 0
    touches = []
    goal_t = None
    gx, gy = ((v + 0.5) * world.cell for v in world.goal)
    while sim.t_us < seconds * 1_000_000 and sim.proc is not None:
        before = sim.robot.collisions
        sim.run(sim.t_us + STEP_US, budget_s=30.0)
        r = sim.robot
        if dump:
            lines = list(sim.logs)
            start = next((k + 1 for k, ln in enumerate(lines) if ln is dumped), 0)
            for ln in lines[start:]:
                if ln.source == "robot":
                    print(f"    {ln.t_us / 1e6:7.2f} ({r.x:.2f}, {r.y:.2f}, {math.degrees(r.heading):4.0f})"
                          f" {ln.text}")
            dumped = lines[-1] if lines else None
        if r.collisions > before:
            last_log = next((ln.text for ln in reversed(sim.logs) if ln.source == "robot"), "")
            touches.append((sim.t_us / 1e6, r.x, r.y, re.sub(r"-?\d+", "N", last_log)))
            if verbose:
                lines = [ln for ln in sim.logs if ln.source == "robot"][-12:]
                print(f"  touch #{r.collisions} at {sim.t_us / 1e6:.1f} s, axle ({r.x:.2f}, {r.y:.2f})"
                      f" heading {math.degrees(r.heading):.0f}, last log:")
                for ln in lines:
                    print(f"    {ln.t_us / 1e6:7.2f} {ln.text}")
        if math.hypot(r.x - last[0], r.y - last[1]) > STILL_M:
            last = (r.x, r.y)
            still_from = sim.t_us
        worst_still = max(worst_still, sim.t_us - still_from)
        cx, cy, _, _ = r.footprint(r.x, r.y, r.heading)
        if math.hypot(cx - gx, cy - gy) < GOAL_M:
            goal_t = sim.t_us / 1e6
            break
    sim.stop_process()
    return {
        "touches": sim.robot.collisions,
        "goal": goal_t,
        "still": worst_still / 1e6,
        "trail": list(sim.trail),
        "hits": touches,
    }


def save_png(world, res, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 7))
    c = world.cell
    for j in range(world.height):
        for i in range(world.width):
            if world.is_wall(i, j):
                ax.add_patch(plt.Rectangle((i * c, j * c), c, c, color="0.25"))
    gx, gy = world.goal
    ax.add_patch(plt.Rectangle((gx * c, gy * c), c, c, color="tab:green"))
    xs, ys = zip(*res["trail"])
    ax.plot(xs, ys, color="tab:blue", lw=1)
    for _, x, y, _ in res["hits"]:
        ax.plot(x, y, "rx", ms=8)
    ax.set_aspect("equal")
    ax.set_xlim(0, world.width * c)
    ax.set_ylim(0, world.height * c)
    ax.set_title(path.stem)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=90)
    plt.close(fig)


def main():
    all_s = scenarios()
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", help="scenario names or prefixes (default: all)")
    ap.add_argument("--seeds", default="1", help="comma separated, e.g. 1,2,3")
    ap.add_argument("--time", type=float, default=300.0, help="simulated seconds per run")
    ap.add_argument("--png", type=Path, help="save the trail of every run here")
    ap.add_argument("-v", action="store_true", help="robot log around each touch")
    ap.add_argument("--robot", type=Path, default=ROBOT, help="robot program to test")
    ap.add_argument("--log", action="store_true", help="print the whole robot log")
    args = ap.parse_args()

    if not args.robot.exists():
        sys.exit("run: make -C firmware sim")
    picked = [n for n in all_s if not args.names or any(n.startswith(p) for p in args.names)]
    seeds = [int(s) for s in args.seeds.split(",")]
    total_touch = 0
    goals = 0
    causes = Counter()
    per_map = {}
    per_map = {}
    print(f"{'run':<20}{'touches':>8}{'goal s':>9}{'still s':>9}")
    for name in picked:
        for seed in seeds:
            world = all_s[name](seed)
            res = run(world, args.robot, seed, args.time, args.v, args.log)
            total_touch += res["touches"]
            goals += res["goal"] is not None
            causes.update(h[3] for h in res["hits"])
            m = per_map.setdefault(name, [0, 0, 0, 0.0])
            m[0] += res["touches"]
            m[1] += res["goal"] is not None
            m[2] += 1
            m[3] = max(m[3], res["still"])
            goal = f"{res['goal']:.1f}" if res["goal"] is not None else "-"
            print(f"{name + ' ' + str(seed):<20}{res['touches']:>8}{goal:>9}{res['still']:>9.1f}",
                  flush=True)
            if args.png:
                save_png(world, res, args.png / f"{name}_{seed}.png")
    for name, (t, g, n, still) in per_map.items():
        print(f"  {name:<16} touches {t:4}  goals {g}/{n}  worst still {still:.0f} s")
    print(f"total touches {total_touch}, goals {goals}/{len(picked) * len(seeds)}")
    if causes:
        print("last robot log before a touch:")
        for text, n in causes.most_common(8):
            print(f"  {n:4} {text}")


if __name__ == "__main__":
    main()
