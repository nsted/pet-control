"""Speed (2-D magnitude, a rolling gait moves sideways to its long axis) and whole-body roll rate of the searched ROLLING gaits (data/rl/gait_search/r7c/roll_travel_n11_s*.json, objective roll_travel under the 7 rad/s ramp)
on fresh rugged terrain at relief 0 / 4 / 8 / 12 cm, next to the library forward gait and the rugged-curriculum forward gait (same measure). 24 terrains per cell."""

from __future__ import annotations

import glob
import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from petctl.rl.gait_eval import build_sim, evaluate_gait
from petctl.sim.terrain import generate_rugged

_S: dict = {}


def episode(job):
    p, amp, seed = job
    if "sim" not in _S:
        _S["sim"] = build_sim(11, terrain=generate_rugged(0.0, 0))
    sim = _S["sim"]
    sim.set_terrain(generate_rugged(amp, seed))
    r = evaluate_gait(np.array(p), 11, seconds=14.0, sim=sim, max_target_rate=7.0)
    return None if not r.ok else (float(r.speed), abs(float(r.roll_rate)))


def main() -> None:
    gaits = {}
    for f in sorted(glob.glob("data/rl/gait_search/r7c/roll_travel_n11_s*.json")):
        d = json.load(open(f))
        gaits[f"roll-travel seed {Path(f).stem[-1]}"] = d["params"]
    gaits["library forward"] = max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"]
    gaits["curriculum forward"] = json.loads(Path("data/selfmodel/terrain_curriculum_forward.json").read_text())["ladder"][-1]["params"]
    with get_context("spawn").Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 8) as pool:
        for name, p in gaits.items():
            row = []
            for amp in (0.0, 0.04, 0.08, 0.12):
                res = [x for x in pool.map(episode, [(p, amp, 700000 + 17 * k) for k in range(24)], chunksize=2) if x is not None]
                row.append(f"{amp * 100:2.0f} cm: speed {np.mean([x[0] for x in res]) * 100:5.1f} cm/s, roll {np.mean([x[1] for x in res]):4.2f}")
            print(f"ROLLEVAL {name:20s} | " + " | ".join(row), flush=True)
    print("ROLLEVAL_DONE", flush=True)


if __name__ == "__main__":
    main()
