"""Porównanie sterowników w symulatorze (bez okna, szybciej niż czas rzeczywisty).

    python3 -m analiza.porownanie                 # it2, t1, crisp; 3 poziomy szumu; 10 seedów
    python3 -m analiza.porownanie --quick it2     # jeden przejazd, do szybkiego sprawdzania

it2   - przedziałowy (type-2) sterownik Sugeno (domyślny w firmware)
t1    - te same reguły jako zwykły (type-1) sterownik Sugeno
crisp - sterownik nierozmyty (ostre if/else)

Wyniki: results/wyniki.md, results/trajektorie.png
"""
import argparse
import re
import statistics
import subprocess
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

from sim.hardware import Hardware
from sim.simulation import Simulation
from sim.world import World

ROOT = Path(__file__).resolve().parent.parent
FIRMWARE = ROOT / "firmware"
MAP = ROOT / "maps" / "demo.json"
RESULTS = ROOT / "results"

CONTROLLERS = ["it2", "t1", "crisp"]
NOISE_CM = [0.2, 1.0, 2.0]   # odchylenie standardowe szumu sonaru (0.2 cm = HC-SR04 z symulatora)
SEEDS = list(range(1, 11))
DURATION_S = 600.0

LOG_RE = re.compile(r"err=(-?\d+) derr=(-?\d+) -> steer=(-?\d+)")


def build(controller: str) -> Path:
    rel = f"build/robot_sim_{controller}"
    subprocess.run(["make", "-s", "-B", "-C", str(FIRMWARE), "sim",
                    f"CONTROLLER={controller}", f"SIM_BIN={rel}"], check=True)
    return FIRMWARE / rel


def run_one(args):
    controller, binary, seed, noise_cm = args
    hw = Hardware()
    hw = replace(hw, sonar=replace(hw.sonar, noise_abs=noise_cm / 100))
    sim = Simulation(World.load(MAP), hw, [str(binary)], seed=seed)
    errs, steers, logs = [], [], []
    try:
        while sim.t_us < DURATION_S * 1e6 and sim.proc is not None and sim.goal_time_us is None:
            sim.run(sim.t_us + 500_000, budget_s=60)
            while sim.logs:
                line = sim.logs.popleft()
                if line.source != "robot":
                    continue
                logs.append(f"{line.t_us / 1e6:7.2f} {line.text}")
                m = LOG_RE.search(line.text)
                if m:
                    errs.append(int(m.group(1)))
                    steers.append(int(m.group(3)) / 100)
    finally:
        sim.stop_process()
    goal = sim.goal_time_us / 1e6 if sim.goal_time_us is not None else None
    return dict(controller=controller, seed=seed, noise=noise_cm, goal=goal,
                collisions=sim.robot.collisions,
                mae=statistics.fmean(abs(e) for e in errs) if errs else None,
                # średnia zmiana skrętu między pętlami = "nerwowość" sterowania
                jerk=statistics.fmean(abs(a - b) for a, b in zip(steers, steers[1:]))
                if len(steers) > 1 else None,
                trail=list(sim.trail), logs=logs)


def plot(results, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    world = World.load(MAP)
    walls = [[world.is_wall(i, j) for i in range(world.width)] for j in range(world.height)]
    w, h = world.size_m
    noises = sorted({r["noise"] for r in results})
    ctrls = [c for c in CONTROLLERS if any(r["controller"] == c for r in results)]
    fig, axes = plt.subplots(len(noises), len(ctrls), figsize=(4.2 * len(ctrls), 4.4 * len(noises)),
                             squeeze=False)
    for row, noise in enumerate(noises):
        for col, ctrl in enumerate(ctrls):
            ax = axes[row][col]
            ax.imshow(walls, origin="lower", extent=[0, w, 0, h], cmap="Greys", vmin=0, vmax=1.4)
            rs = [r for r in results if r["controller"] == ctrl and r["noise"] == noise]
            for k, r in enumerate(rs):
                xs, ys = zip(*r["trail"])
                ax.plot(xs, ys, lw=.8, alpha=.7, color=plt.cm.tab10(k % 10))
            gx, gy = world.goal
            ax.add_patch(plt.Rectangle((gx * world.cell, gy * world.cell), world.cell, world.cell,
                                       color="lime", alpha=.6))
            reached = sum(r["goal"] is not None for r in rs)
            ax.set_title(f"{ctrl}, szum {noise} cm: cel {reached}/{len(rs)}")
            ax.set_xticks([])
            ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def fmt(values, spec):
    values = [v for v in values if v is not None]
    return format(statistics.fmean(values), spec) if values else "-"


def table(results):
    lines = ["| sterownik | szum [cm] | dotarł do celu | czas do celu [s] | kolizje (suma) "
             "| śr. \\|błąd\\| odległości [cm] | śr. zmiana skrętu |",
             "|---|---|---|---|---|---|---|"]
    for noise in sorted({r["noise"] for r in results}):
        for ctrl in CONTROLLERS:
            rs = [r for r in results if r["controller"] == ctrl and r["noise"] == noise]
            if not rs:
                continue
            reached = [r for r in rs if r["goal"] is not None]
            lines.append(f"| {ctrl} | {noise} | {len(reached)}/{len(rs)} "
                         f"| {fmt([r['goal'] for r in reached], '.1f')} "
                         f"| {sum(r['collisions'] for r in rs)} "
                         f"| {fmt([r['mae'] for r in rs], '.2f')} "
                         f"| {fmt([r['jerk'] for r in rs], '.3f')} |")
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("controllers", nargs="*", default=CONTROLLERS)
    ap.add_argument("--quick", action="store_true", help="jeden przejazd, seed 1, wypisz log")
    ap.add_argument("--noise", type=float, default=0.2, help="szum dla --quick [cm]")
    ap.add_argument("--seed", type=int, default=1, help="seed dla --quick")
    ap.add_argument("--log", type=int, default=25, help="ile ostatnich linii logu wypisać")
    args = ap.parse_args()

    binaries = {c: build(c) for c in args.controllers}
    if args.quick:
        results = []
        for c in args.controllers:
            r = run_one((c, binaries[c], args.seed, args.noise))
            print("\n".join(r["logs"][-args.log:]))
            results.append(r)
        print("\n".join(table(results)))
        RESULTS.mkdir(exist_ok=True)
        (RESULTS / "quick_log.txt").write_text("\n".join(results[-1]["logs"]), encoding="utf-8")
        plot(results, RESULTS / "quick.png")
        return

    jobs = [(c, binaries[c], s, n) for n in NOISE_CM for c in args.controllers for s in SEEDS]
    results = []
    with Pool() as pool:
        for r in pool.imap_unordered(run_one, jobs):
            print(f"{r['controller']:5s} szum {r['noise']} seed {r['seed']:2d}: "
                  f"{'cel w %.1f s' % r['goal'] if r['goal'] else 'BRAK celu'}, "
                  f"kolizje {r['collisions']}", flush=True)
            results.append(r)
    results.sort(key=lambda r: (r["noise"], CONTROLLERS.index(r["controller"]), r["seed"]))

    RESULTS.mkdir(exist_ok=True)
    plot(results, RESULTS / "trajektorie.png")
    lines = ["# Porównanie sterowników (symulator)", "",
             f"Mapa `maps/demo.json`, seedy {SEEDS[0]}-{SEEDS[-1]}, limit {DURATION_S:.0f} s. "
             "Wygenerowane przez `python3 -m analiza.porownanie`.", ""] + table(results)
    lines += ["", "![trajektorie](trajektorie.png)", ""]
    (RESULTS / "wyniki.md").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(table(results)))


if __name__ == "__main__":
    main()
