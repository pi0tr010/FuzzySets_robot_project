"""Train ANFIS and MLP on every dataset, compare them, export the robot models to C.

    python3 -m ml.train_compare            # all datasets
    python3 -m ml.train_compare robot      # selected ones

Outputs: results/metrics.md, results/metrics.json, results/figures/*.png,
firmware/include/anfis_params.h, firmware/include/mlp_params.h.
"""
import json
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ml import datasets
from ml.anfis import ANFIS
from ml.export_c import write_anfis_header, write_mlp_header
from ml.mlp import MLP

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
FIGURES = RESULTS / "figures"
MLP_SEEDS = [0, 1, 2, 3, 4]

# Both models get (almost) the same number of trainable parameters.
CONFIG = {
    "robot": {
        "loader": datasets.load_robot,
        "anfis": dict(n_mfs=[3, 3, 3], epochs=300, lr=0.02),
        "mlp": dict(hidden=39, epochs=800, lr=2e-3, batch_size=64),
    },
    "mackey": {
        "loader": datasets.load_mackey,
        "anfis": dict(n_mfs=[2, 2, 2, 2], epochs=500, lr=0.01),
        "mlp": dict(hidden=16, epochs=3000, lr=3e-3, batch_size=32),
    },
    "sinc": {
        "loader": datasets.load_sinc,
        "anfis": dict(n_mfs=[4, 4], epochs=1000, lr=0.01),
        "mlp": dict(hidden=16, epochs=5000, lr=3e-3, batch_size=16),
    },
}


def metrics(y, y_hat):
    err = y_hat - y
    ss_res = (err ** 2).sum(0)
    ss_tot = ((y - y.mean(0)) ** 2).sum(0) + 1e-12
    return {
        "rmse": np.sqrt((err ** 2).mean(0)).tolist(),
        "mae": np.abs(err).mean(0).tolist(),
        "r2": (1 - ss_res / ss_tot).tolist(),
    }


def inference_us(model, x, repeat=20):
    t0 = time.perf_counter()
    for _ in range(repeat):
        model.predict(x)
    return (time.perf_counter() - t0) / repeat / len(x) * 1e6


def evaluate(model, ds):
    out = {split: metrics(ds[split][1].reshape(len(ds[split][1]), -1), model.predict(ds[split][0]))
           for split in ("train", "val", "test")}
    out.update(n_params=model.n_params, best_epoch=model.best_epoch,
               epochs=len(model.history["train_rmse"]),
               train_time_s=model.train_time_s, infer_us=inference_us(model, ds["test"][0]))
    return out


# ------------------------------------------------------------------ plots

def plot_learning(name, anfis, mlp):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, (label, m) in zip(axes, (("ANFIS", anfis), ("MLP", mlp))):
        ax.semilogy(m.history["train_rmse"], label="trening")
        ax.semilogy(m.history["val_rmse"], label="walidacja")
        ax.axvline(m.best_epoch - 1, color="k", ls=":", lw=1, label=f"najlepsza epoka {m.best_epoch}")
        ax.set_title(f"{label} - krzywa uczenia")
        ax.set_xlabel("epoka"); ax.set_ylabel("RMSE"); ax.grid(alpha=.3); ax.legend()
    fig.tight_layout(); fig.savefig(FIGURES / f"{name}_learning.png", dpi=120); plt.close(fig)


def plot_mfs(name, anfis, ds):
    x = ds["train"][0]
    n = anfis.n_in
    fig, axes = plt.subplots(1, n, figsize=(4 * n, 3.3))
    for i, ax in enumerate(np.atleast_1d(axes)):
        grid = np.linspace(x[:, i].min(), x[:, i].max(), 300)
        ini, cur = anfis.membership(i, grid)
        for k in range(len(cur)):
            ax.plot(grid, ini[k], ls="--", color=f"C{k}", alpha=.5)
            ax.plot(grid, cur[k], color=f"C{k}", label=f"MF{k + 1}")
        ax.set_title(ds["inputs"][i]); ax.set_ylim(0, 1.05); ax.grid(alpha=.3)
    np.atleast_1d(axes)[0].set_ylabel("przynależność  (-- przed, — po uczeniu)")
    fig.tight_layout(); fig.savefig(FIGURES / f"{name}_mfs.png", dpi=120); plt.close(fig)


def plot_predictions(name, anfis, mlp, ds):
    x, y = ds["test"]
    pa, pm = anfis.predict(x), mlp.predict(x)
    if name == "sinc":
        g = ds["test_grid"]; shape = (len(g), len(g))
        fig, axes = plt.subplots(1, 5, figsize=(20, 3.8))
        panels = [("cel z", y), ("ANFIS", pa), ("MLP", pm), ("|błąd| ANFIS", np.abs(pa - y)),
                  ("|błąd| MLP", np.abs(pm - y))]
        emax = max(np.abs(pa - y).max(), np.abs(pm - y).max())
        for k, (ax, (title, v)) in enumerate(zip(axes, panels)):
            kw = dict(vmin=0, vmax=emax, cmap="magma") if k >= 3 else dict(vmin=-0.25, vmax=1, cmap="viridis")
            im = ax.imshow(v.reshape(shape).T, origin="lower", extent=[-10, 10, -10, 10], **kw)
            ax.set_title(title); fig.colorbar(im, ax=ax, fraction=.046)
        tr = ds["train"][0]
        axes[0].plot(tr[:, 0], tr[:, 1], "w.", ms=3)
    elif name == "mackey":
        t = ds["t_test"]
        fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
        axes[0].plot(t, y[:, 0], "k", lw=1.2, label="x(t+6)")
        axes[0].plot(t, pa[:, 0], "C0", lw=.9, label="ANFIS")
        axes[0].plot(t, pm[:, 0], "C1", lw=.9, ls="--", label="MLP")
        axes[0].legend(); axes[0].set_title("Mackey-Glass - zbiór testowy"); axes[0].grid(alpha=.3)
        axes[1].plot(t, pa[:, 0] - y[:, 0], "C0", lw=.9, label="błąd ANFIS")
        axes[1].plot(t, pm[:, 0] - y[:, 0], "C1", lw=.9, label="błąd MLP")
        axes[1].legend(); axes[1].set_xlabel("t"); axes[1].grid(alpha=.3)
    else:
        seg = slice(0, min(600, len(y)))
        fig, axes = plt.subplots(2, 2, figsize=(13, 7), gridspec_kw=dict(width_ratios=[2.2, 1]))
        for row, out in enumerate(ds["outputs"]):
            ax = axes[row, 0]
            ax.plot(y[seg, row], "k", lw=1.2, label="ekspert TSK")
            ax.plot(pa[seg, row], "C0", lw=.9, label="ANFIS")
            ax.plot(pm[seg, row], "C1", lw=.9, ls="--", label="MLP")
            ax.set_ylabel(out); ax.grid(alpha=.3); ax.legend(loc="upper right")
            ax = axes[row, 1]
            ax.plot(y[:, row], pa[:, row], "C0.", ms=2, alpha=.4, label="ANFIS")
            ax.plot(y[:, row], pm[:, row], "C1.", ms=2, alpha=.4, label="MLP")
            lim = [y[:, row].min(), y[:, row].max()]
            ax.plot(lim, lim, "k", lw=1); ax.set_xlabel(f"{out} wzorcowe"); ax.set_ylabel("predykcja")
            ax.grid(alpha=.3); ax.legend()
        axes[0, 0].set_title("Fragment przejazdu testowego")
        axes[1, 0].set_xlabel("próbka")
    fig.tight_layout(); fig.savefig(FIGURES / f"{name}_predictions.png", dpi=120); plt.close(fig)


# ---------------------------------------------------------------- report

def fmt(v):
    return f"{v:.4f}" if abs(v) >= 1e-3 else f"{v:.2e}"


def write_report(all_results):
    lines = ["# Porównanie ANFIS i MLP - wyniki\n",
             "Wygenerowane przez `python3 -m ml.train_compare`. RMSE/MAE w jednostkach wyjścia, "
             f"MLP: średnia ± odchylenie z {len(MLP_SEEDS)} inicjalizacji (seed), "
             "ANFIS jest deterministyczny.\n"]
    for name, r in all_results.items():
        lines.append(f"\n## {r['title']}\n")
        lines.append(f"Próbki train/val/test: {r['sizes']['train']}/{r['sizes']['val']}/{r['sizes']['test']}. "
                     f"ANFIS: {r['anfis']['structure']}, MLP: {r['mlp']['structure']}.\n")
        lines.append("| wyjście | model | RMSE train | RMSE test | MAE test | R² test |")
        lines.append("|---|---|---|---|---|---|")
        for o, out in enumerate(r["outputs"]):
            a, m = r["anfis"], r["mlp"]
            lines.append(f"| {out} | ANFIS | {fmt(a['train']['rmse'][o])} | **{fmt(a['test']['rmse'][o])}** | "
                         f"{fmt(a['test']['mae'][o])} | {a['test']['r2'][o]:.4f} |")
            ms = m["seeds_test_rmse"]
            lines.append(f"| {out} | MLP | {fmt(m['train']['rmse'][o])} | **{fmt(m['test']['rmse'][o])}** "
                         f"({fmt(np.mean([s[o] for s in ms]))} ± {fmt(np.std([s[o] for s in ms]))}) | "
                         f"{fmt(m['test']['mae'][o])} | {m['test']['r2'][o]:.4f} |")
        lines.append("\n| model | parametry | epoki (najlepsza) | czas uczenia [s] | inferencja [µs/próbkę] |")
        lines.append("|---|---|---|---|---|")
        for label in ("anfis", "mlp"):
            x = r[label]
            lines.append(f"| {label.upper()} | {x['n_params']} | {x['epochs']} ({x['best_epoch']}) | "
                         f"{x['train_time_s']:.1f} | {x['infer_us']:.2f} |")
        lines.append(f"\n![krzywe uczenia](figures/{name}_learning.png)\n")
        lines.append(f"![predykcje](figures/{name}_predictions.png)\n")
        lines.append(f"![funkcje przynależności ANFIS](figures/{name}_mfs.png)\n")
    (RESULTS / "metrics.md").write_text("\n".join(lines), encoding="utf-8")


def main(names):
    FIGURES.mkdir(parents=True, exist_ok=True)
    json_path = RESULTS / "metrics.json"
    all_results = json.loads(json_path.read_text()) if json_path.exists() else {}

    for name in names:
        cfg = CONFIG[name]
        ds = cfg["loader"]()
        print(f"=== {name}: train {len(ds['train'][0])}  val {len(ds['val'][0])}  test {len(ds['test'][0])}",
              flush=True)

        anfis = ANFIS(**cfg["anfis"]).fit(*ds["train"], *ds["val"], verbose=True)
        res_a = evaluate(anfis, ds)
        res_a["structure"] = (f"{anfis.n_mfs} MF Gaussa, {anfis.n_rules} reguł Sugeno 1. rzędu, "
                              f"{anfis.n_params} parametrów")

        mlps = []
        for seed in MLP_SEEDS:
            m = MLP(**cfg["mlp"], seed=seed).fit(*ds["train"], *ds["val"], verbose=(seed == 0))
            mlps.append((min(m.history["val_rmse"]), m))
        mlp = min(mlps, key=lambda t: t[0])[1]
        res_m = evaluate(mlp, ds)
        res_m["structure"] = (f"{ds['train'][0].shape[1]}-{mlp.hidden}-{len(ds['outputs'])} (tanh), "
                              f"{mlp.n_params} parametrów")
        res_m["seeds_test_rmse"] = [metrics(ds["test"][1].reshape(len(ds["test"][1]), -1),
                                            m.predict(ds["test"][0]))["rmse"] for _, m in mlps]
        res_m["train_time_s"] = sum(m.train_time_s for _, m in mlps) / len(mlps)

        for label, r in (("ANFIS", res_a), ("MLP", res_m)):
            print(f"  {label:5s} test RMSE {np.round(r['test']['rmse'], 5)}  R2 {np.round(r['test']['r2'], 4)}"
                  f"  params {r['n_params']}  time {r['train_time_s']:.1f}s", flush=True)

        plot_learning(name, anfis, mlp)
        plot_mfs(name, anfis, ds)
        plot_predictions(name, anfis, mlp, ds)

        all_results[name] = {
            "title": ds["title"], "inputs": ds["inputs"], "outputs": ds["outputs"],
            "sizes": {k: len(ds[k][0]) for k in ("train", "val", "test")},
            "anfis": res_a, "mlp": res_m,
        }

        if name == "robot":
            inc = ROOT / "firmware" / "include"
            src = "data/robot_wallfollow.csv"
            write_anfis_header(anfis, inc / "anfis_params.h", src)
            write_mlp_header(mlp, inc / "mlp_params.h", src)
            np.savez(RESULTS / "robot_models_reference.npz",
                     x=ds["test"][0], anfis=anfis.predict(ds["test"][0]), mlp=mlp.predict(ds["test"][0]))
            print("  exported firmware/include/anfis_params.h, mlp_params.h", flush=True)

    json_path.write_text(json.dumps(all_results, indent=2))
    write_report(all_results)
    print("wrote results/metrics.md")


if __name__ == "__main__":
    main(sys.argv[1:] or list(CONFIG))
