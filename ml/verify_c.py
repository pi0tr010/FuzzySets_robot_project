"""Check that the exported C models (firmware/src/anfis.c, mlp.c) give the same
outputs as the Python models on the robot test set.

    python3 -m ml.verify_c
"""
import ctypes
import subprocess
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware"


class FuzzyOut(ctypes.Structure):
    _fields_ = [("steer", ctypes.c_float), ("speed", ctypes.c_float)]


def build_library(out_dir: Path) -> Path:
    lib = out_dir / "libmodels.so"
    subprocess.run(["cc", "-std=c99", "-O2", "-Wall", "-Wextra", "-fPIC", "-shared",
                    "-I", str(FIRMWARE / "include"), "-o", str(lib),
                    str(FIRMWARE / "src" / "anfis.c"), str(FIRMWARE / "src" / "mlp.c"), "-lm"],
                   check=True)
    return lib


def run_c(fn, x):
    out = FuzzyOut()
    y = np.empty((len(x), 2))
    for k, (r, f, a) in enumerate(x):
        fn(ctypes.c_uint16(int(r)), ctypes.c_uint16(int(f)), ctypes.c_float(a), ctypes.byref(out))
        y[k] = out.steer, out.speed
    return y


def main():
    ref = np.load(ROOT / "results" / "robot_models_reference.npz")
    x = ref["x"]
    with tempfile.TemporaryDirectory() as tmp:
        lib = ctypes.CDLL(str(build_library(Path(tmp))))
        worst = 0.0
        for name in ("anfis", "mlp"):
            fn = getattr(lib, f"{name}_wall_follow")
            fn.restype = None
            y_c = run_c(fn, x)
            y_py = ref[name].copy()
            y_py[:, 0] = np.clip(y_py[:, 0], -1, 1)
            y_py[:, 1] = np.clip(y_py[:, 1], 0, 1)
            diff = np.abs(y_c - y_py).max()
            worst = max(worst, diff)
            print(f"{name:5s}: {len(x)} test samples, max |C - Python| = {diff:.2e}")
    if worst > 1e-3:
        raise SystemExit("C export does not match the Python model")
    print("C export OK")


if __name__ == "__main__":
    main()
