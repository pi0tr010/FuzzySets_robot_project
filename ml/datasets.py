"""Datasets used to compare ANFIS with the MLP.

Every loader returns a dict with train / val / test splits (x, y), input and
output names. The validation split is only used to pick the best epoch, the
test split is never seen during training.

    robot   - wall following, recorded in the maze simulator (ml/collect_robot_data.py)
    mackey  - Mackey-Glass chaotic time series, 6-step-ahead prediction (Jang 1993)
    sinc2d  - z = sinc(x) * sinc(y), two-input nonlinear function (Jang 1993)
"""
import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data"


def _write_csv(path, header, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def _random_val(x, y, frac, seed):
    rng = np.random.default_rng(seed)
    idx = rng.permutation(len(x))
    n_val = int(round(frac * len(x)))
    v, t = idx[:n_val], idx[n_val:]
    return (x[t], y[t]), (x[v], y[v])


# ----------------------------------------------------------------- robot

def load_robot(path=DATA / "robot_wallfollow.csv"):
    """Split by run so that test trajectories are never seen in training:
    run % 4 == 3 -> test, run % 4 == 1 -> validation, the rest -> train."""
    if not path.exists():
        raise FileNotFoundError(f"{path} missing - run: python3 -m ml.collect_robot_data")
    data = np.genfromtxt(path, delimiter=",", names=True)
    x = np.column_stack([data["right_cm"], data["front_cm"], data["angle_deg"]])
    y = np.column_stack([data["steer"], data["speed"]])
    run = data["run"].astype(int)
    parts = {name: run % 4 == k for name, k in (("test", 3), ("val", 1))}
    parts["train"] = ~(parts["test"] | parts["val"])
    return {
        "name": "robot",
        "title": "Robot - podążanie za ścianą (symulator)",
        "inputs": ["right_cm", "front_cm", "angle_deg"],
        "outputs": ["steer", "speed"],
        **{k: (x[m], y[m]) for k, m in parts.items()},
    }


# ---------------------------------------------------------- Mackey-Glass

def mackey_glass_series(n=1200, tau=17, beta=0.2, gamma=0.1, power=10, x0=1.2, dt=0.1):
    """dx/dt = beta x(t-tau) / (1 + x(t-tau)^10) - gamma x(t), RK4 with a fixed
    history buffer (x(t) = x0 for t <= 0). Returns x sampled at t = 0, 1, ..., n-1."""
    steps_per_unit = int(round(1 / dt))
    lag = tau * steps_per_unit
    total = n * steps_per_unit
    x = np.empty(total + lag + 1)
    x[:lag + 1] = x0

    def f(xt, xlag):
        return beta * xlag / (1 + xlag ** power) - gamma * xt

    for k in range(lag, lag + total):
        xl0 = x[k - lag]
        xl1 = 0.5 * (x[k - lag] + x[k - lag + 1])
        xl2 = x[k - lag + 1]
        k1 = f(x[k], xl0)
        k2 = f(x[k] + 0.5 * dt * k1, xl1)
        k3 = f(x[k] + 0.5 * dt * k2, xl1)
        k4 = f(x[k] + dt * k3, xl2)
        x[k + 1] = x[k] + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x[lag::steps_per_unit][:n]


def load_mackey(seed=0):
    """Inputs x(t-18), x(t-12), x(t-6), x(t), output x(t+6), t = 118..1117.
    First 500 pairs: training (20 % of them for validation), last 500: test."""
    series = mackey_glass_series()
    t = np.arange(118, 1118)
    x = np.column_stack([series[t - 18], series[t - 12], series[t - 6], series[t]])
    y = series[t + 6].reshape(-1, 1)
    _write_csv(DATA / "mackey_glass.csv", ["t", "x_t-18", "x_t-12", "x_t-6", "x_t", "x_t+6"],
               np.column_stack([t, x, y]).round(6).tolist())
    train, val = _random_val(x[:500], y[:500], 0.2, seed)
    return {
        "name": "mackey",
        "title": "Mackey-Glass - predykcja szeregu czasowego (t+6)",
        "inputs": ["x(t-18)", "x(t-12)", "x(t-6)", "x(t)"],
        "outputs": ["x(t+6)"],
        "train": train, "val": val, "test": (x[500:], y[500:]),
        "t_test": t[500:],
    }


# ---------------------------------------------------------------- sinc2D

def _sinc2d(x):
    return (np.sinc(x[:, 0] / np.pi) * np.sinc(x[:, 1] / np.pi)).reshape(-1, 1)


def load_sinc(seed=0):
    """z = sin(x)/x * sin(y)/y on [-10, 10]^2. Train: 11x11 grid (121 points),
    validation: 60 random points, test: 41x41 grid (generalisation between nodes)."""
    g = np.linspace(-10, 10, 11)
    x_train = np.array([(a, b) for a in g for b in g])
    rng = np.random.default_rng(seed)
    x_val = rng.uniform(-10, 10, size=(60, 2))
    gt = np.linspace(-10, 10, 41)
    x_test = np.array([(a, b) for a in gt for b in gt])
    rows = ([("train", *p, *_sinc2d(p[None])[0]) for p in x_train]
            + [("val", *p, *_sinc2d(p[None])[0]) for p in x_val]
            + [("test", *p, *_sinc2d(p[None])[0]) for p in x_test])
    _write_csv(DATA / "sinc2d.csv", ["split", "x", "y", "z"],
               [(s, round(a, 6), round(b, 6), round(z, 6)) for s, a, b, z in rows])
    return {
        "name": "sinc",
        "title": "sinc 2D - aproksymacja funkcji nieliniowej",
        "inputs": ["x", "y"],
        "outputs": ["z"],
        "train": (x_train, _sinc2d(x_train)),
        "val": (x_val, _sinc2d(x_val)),
        "test": (x_test, _sinc2d(x_test)),
        "test_grid": gt,
    }
