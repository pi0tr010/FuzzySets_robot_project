"""Collect the robot wall-following dataset from the simulator.

The firmware is built with LOG_TRAINING_DATA, so every control step logs
    D <right_cm> <front_cm> <angle*10> <steer*1000> <speed*1000>
i.e. the controller inputs seen by the robot (noisy sonar, filtered exactly as
in flight) and the answer of the hand-designed TSK controller (the expert).

Stage 1 (default): the expert drives. To cover states away from its own path
(otherwise the learned model never sees what to do after a mistake) part of
the runs add a random steering offset to the motors (EXPLORE_STEER) - the
logged label is still the expert's undisturbed answer.

Stage 2 (--dagger, DAgger - Ross et al. 2011): the trained ANFIS / MLP drive
(half of the runs each), the expert labels the states they visit, the runs are
appended to the dataset. Retraining on the aggregate fixes the distribution
shift between the expert's and the learner's own trajectories.

Usage (inside the container):
    python3 -m ml.collect_robot_data            # stage 1, overwrites the CSV
    python3 -m ml.collect_robot_data --dagger   # stage 2, appends
"""
import csv
import sys

from .simrun import ROOT, build, run

OUT = ROOT / "data" / "robot_wallfollow.csv"
HEADER = ["run", "seed", "driver", "explore", "right_cm", "front_cm", "angle_deg", "steer", "speed"]

# (driver, seed, exploration amplitude); runs with run_id % 4 == 3 form the test set.
EXPERT_RUNS = [("tsk", s, 0.0) for s in range(1, 7)] + [("tsk", s, 0.4) for s in range(7, 13)] + \
              [("tsk", s, 0.8) for s in range(13, 17)]
DAGGER_RUNS = [(("anfis", "mlp")[k % 2], 101 + k, 0.0) for k in range(8)]
DURATION_S = 300.0


def collect(runs, first_run_id):
    binaries = {}
    rows = []
    for k, (driver, seed, explore) in enumerate(runs):
        run_id = first_run_id + k
        key = (driver, explore)
        if key not in binaries:
            flags = "-DLOG_TRAINING_DATA" + (f" -DEXPLORE_STEER={explore}f" if explore > 0 else "")
            binaries[key] = build(driver, name=f"collect_{driver}_{int(explore * 10)}", extra_cflags=flags)
        res = run(binaries[key], seed, DURATION_S, stop_at_goal=False, keep_logs=True)
        n0 = len(rows)
        for text in res.logs:
            if not text.startswith("D "):
                continue
            r, f, a10, s1000, v1000 = (int(v) for v in text.split()[1:6])
            rows.append([run_id, seed, driver, explore, r, f, a10 / 10.0, s1000 / 1000.0, v1000 / 1000.0])
        print(f"run {run_id:2d} {driver:5s} seed {seed:3d} explore {explore:.1f}: {len(rows) - n0:5d} samples, "
              f"goal {'yes' if res.reached else 'no '}  collisions {res.collisions}", flush=True)
    return rows


def main(argv):
    if "--dagger" in argv:
        with OUT.open(newline="") as fh:
            old = list(csv.reader(fh))[1:]
        old = [r for r in old if r[2] == "tsk"]          # re-running stage 2 replaces it
        first = max(int(r[0]) for r in old) + 1
        rows = old + collect(DAGGER_RUNS, first)
    else:
        rows = collect(EXPERT_RUNS, 0)

    OUT.parent.mkdir(parents=True, exist_ok=True)
    with OUT.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(HEADER)
        w.writerows(rows)
    print(f"saved {len(rows)} samples to {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main(sys.argv[1:])
