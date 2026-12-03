"""Wykresy sterownika rozmytego do dokumentacji.

    python3 -m analiza.wykresy

1. sprawdza, że analiza/fuzzy_it2.py liczy to samo co firmware/src/fuzzy.c
   (kod C kompilowany jako biblioteka i wołany przez ctypes),
2. results/funkcje_przynaleznosci.png - zbiory rozmyte z FOU,
3. results/powierzchnia_sterowania.png - skręt(błąd, zmiana błędu) dla IT2 i type-1,
4. results/odpornosc_na_szum.png - rozrzut wyjścia, gdy wejście jest zaszumione.
"""
import ctypes
import random
import statistics
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analiza import fuzzy_it2 as fz

ROOT = Path(__file__).resolve().parent.parent
FIRMWARE = ROOT / "firmware"
RESULTS = ROOT / "results"


class FuzzyOut(ctypes.Structure):
    _fields_ = [("steer", ctypes.c_float), ("speed", ctypes.c_float)]


def c_controller(controller):
    lib = FIRMWARE / "build" / f"libfuzzy_{controller}.so"
    lib.parent.mkdir(exist_ok=True)
    subprocess.run(["cc", "-shared", "-fPIC", "-O2", "-I", str(FIRMWARE / "include"),
                    f"-DCTRL_{controller}", str(FIRMWARE / "src" / "fuzzy.c"), "-o", str(lib)],
                   check=True)
    fn = ctypes.CDLL(str(lib)).fuzzy_control
    fn.argtypes = [ctypes.c_float] * 3 + [ctypes.POINTER(FuzzyOut)]

    def call(err, derr, front):
        out = FuzzyOut()
        fn(err, derr, front, ctypes.byref(out))
        return out.steer, out.speed
    return call


def check_against_c():
    variants = {"it2": lambda *x: fz.control(*x, type2=True),
                "t1": lambda *x: fz.control(*x, type2=False),
                "crisp": fz.control_crisp}
    for name, py in variants.items():
        c = c_controller(name)
        worst = 0.0
        for err in np.arange(-20, 20, 0.7):
            for derr in np.arange(-8, 8, 0.45):
                for front in np.arange(0, 120, 7.3):
                    a, b = py(err, derr, front), c(err, derr, front)
                    worst = max(worst, abs(a[0] - b[0]), abs(a[1] - b[1]))
        print(f"{name:5s}: max różnica Python vs C = {worst:.2e}")
        assert worst < 1e-4, f"{name}: Python i C liczą co innego"


def plot_mfs(path):
    groups = [("błąd odległości e [cm]", fz.ERR_SETS, fz.FOU["err"], (-20, 20)),
              ("zmiana błędu Δe [cm / pętlę]", fz.DERR_SETS, fz.FOU["derr"], (-8, 8)),
              ("odległość z przodu F [cm]", fz.FRONT_SETS, fz.FOU["front"], (0, 120))]
    fig, axes = plt.subplots(1, 3, figsize=(15, 3.8))
    for ax, (title, sets, fou, (x0, x1)) in zip(axes, groups):
        xs = np.linspace(x0, x1, 600)
        for k, (label, abcd) in enumerate(sets.items()):
            lo, up = zip(*(fz.it2_mf(x, abcd, fou) for x in xs))
            color = f"C{k}"
            ax.fill_between(xs, lo, up, color=color, alpha=.25)
            ax.plot(xs, up, color=color, label=f"{label} (górna)")
            ax.plot(xs, lo, color=color, ls="--", label=f"{label} (dolna)")
        ax.set_title(f"{title}, FOU = {fou}")
        ax.set_ylim(0, 1.05)
        ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_surface(path):
    es = np.linspace(-15, 15, 121)
    ds = np.linspace(-6, 6, 97)
    it2 = np.array([[fz.control(e, d, 100, True)[0] for e in es] for d in ds])
    t1 = np.array([[fz.control(e, d, 100, False)[0] for e in es] for d in ds])
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    for ax, z, title, cmap, lim in [(axes[0], it2, "skręt: przedziałowy type-2", "coolwarm", 1),
                                    (axes[1], t1, "skręt: zwykły type-1", "coolwarm", 1),
                                    (axes[2], it2 - t1, "różnica IT2 - T1", "PiYG", .3)]:
        im = ax.contourf(es, ds, z, levels=21, cmap=cmap, vmin=-lim, vmax=lim)
        fig.colorbar(im, ax=ax)
        ax.set_xlabel("błąd e [cm] (+ = za daleko od ściany)")
        ax.set_ylabel("zmiana błędu Δe [cm]")
        ax.set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def noise_test(path):
    """Robot jedzie idealnie (e = 1, Δe = 0), a czujnik ma szum o odchyleniu sigma.
    Mniejszy rozrzut skrętu = spokojniejsza jazda."""
    rng = random.Random(1)
    sigmas = [0.5, 1.0, 2.0, 3.0]
    ctrls = {"IT2": lambda e, d: fz.control(e, d, 100, True)[0],
             "type-1": lambda e, d: fz.control(e, d, 100, False)[0],
             "ostry": lambda e, d: fz.control_crisp(e, d, 100)[0]}
    std = {name: [] for name in ctrls}
    for s in sigmas:
        samples = []
        for _ in range(3000):
            r_prev, r_now = 1 + rng.gauss(0, s), 1 + rng.gauss(0, s)
            samples.append((r_now, r_now - r_prev))
        for name, f in ctrls.items():
            std[name].append(statistics.pstdev(f(e, d) for e, d in samples))
    fig, ax = plt.subplots(figsize=(6.5, 4))
    w = .25
    for k, (name, vals) in enumerate(std.items()):
        ax.bar(np.arange(len(sigmas)) + (k - 1) * w, vals, w, label=name)
    ax.set_xticks(range(len(sigmas)), [f"σ = {s} cm" for s in sigmas])
    ax.set_ylabel("odchylenie std. skrętu")
    ax.set_title("Rozrzut wyjścia przy zaszumionym pomiarze (e = 1 cm, Δe = 0)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print("odchylenie std. skrętu:", {k: [round(v, 3) for v in vs] for k, vs in std.items()})


def main():
    RESULTS.mkdir(exist_ok=True)
    check_against_c()
    plot_mfs(RESULTS / "funkcje_przynaleznosci.png")
    plot_surface(RESULTS / "powierzchnia_sterowania.png")
    noise_test(RESULTS / "odpornosc_na_szum.png")
    print("wykresy zapisane w", RESULTS)


if __name__ == "__main__":
    main()
