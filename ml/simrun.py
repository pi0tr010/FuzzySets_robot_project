"""Headless simulator runs: build a firmware variant and drive the maze."""
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from sim.hardware import Hardware
from sim.simulation import Simulation
from sim.world import World

ROOT = Path(__file__).resolve().parent.parent
FIRMWARE = ROOT / "firmware"
DEFAULT_MAP = ROOT / "maps" / "demo.json"


def build(controller: str, name: str | None = None, extra_cflags: str = "") -> Path:
    """Compile firmware/build/robot_sim_<name> with the chosen controller."""
    rel = f"build/robot_sim_{name or controller}"
    subprocess.run(["make", "-s", "-B", "-C", str(FIRMWARE), "sim",
                    f"CONTROLLER={controller}", f"EXTRA_CFLAGS={extra_cflags}", f"SIM_BIN={rel}"],
                   check=True)
    return FIRMWARE / rel


@dataclass
class RunResult:
    seed: int
    reached: bool
    goal_time_s: float | None
    collisions: int
    sim_time_s: float
    trail: list = field(default_factory=list)
    logs: list = field(default_factory=list)


def run(binary: Path, seed: int, duration_s: float = 900.0, map_path: Path = DEFAULT_MAP,
        stop_at_goal: bool = True, keep_logs: bool = False) -> RunResult:
    world = World.load(map_path)
    sim = Simulation(world, Hardware(), [str(binary)], seed=seed)
    logs = []
    try:
        while sim.t_us < duration_s * 1e6 and sim.proc is not None:
            sim.run(sim.t_us + 500_000, budget_s=60)
            while sim.logs:
                line = sim.logs.popleft()
                if keep_logs and line.source == "robot":
                    logs.append(line.text)
            if stop_at_goal and sim.goal_time_us is not None:
                break
    finally:
        sim.stop_process()
    goal = sim.goal_time_us / 1e6 if sim.goal_time_us is not None else None
    return RunResult(seed=seed, reached=goal is not None, goal_time_s=goal,
                     collisions=sim.robot.collisions, sim_time_s=sim.t_us / 1e6,
                     trail=list(sim.trail), logs=logs)
