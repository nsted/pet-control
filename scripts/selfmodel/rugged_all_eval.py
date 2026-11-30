"""Baseline on the ALL-RUGGED terrain (`generate_rugged(..., flat_start=False)`: relief everywhere, the robot starts on rugged ground; owner 2026-11-30): the library forward gait, the rugged-curriculum forward gait and the
two good rolling gaits (roll-travel seeds 0 and 2) at relief 0 / 4 / 8 / 12 cm, 24 terrains per cell, 14 s, 7 rad/s ramp; 2-D speed and the fraction of episodes below 2 cm/s (stuck). The robot is dropped onto the terrain
and given 1.5 s to settle before the measured window (gait_eval warm-up 3 s).
"""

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
        _S["sim"] = build_sim(11, terrain=generate_rugged(0.0, 0, flat_start=False))
    sim = _S["sim"]
    sim.set_terrain(generate_rugged(amp, seed, flat_start=False))
    r = evaluate_gait(np.array(p), 11, seconds=14.0, sim=sim, max_target_rate=7.0)
    return None if not r.ok else float(r.speed)


def main() -> None:
    gaits = {"library forward": max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"],
             "curriculum forward": json.loads(Path("data/selfmodel/terrain_curriculum_forward.json").read_text())["ladder"][-1]["params"]}
    for sd in (0, 2):
        gaits[f"roll-travel seed {sd}"] = json.load(open(f"data/rl/gait_search/r7c/roll_travel_n11_s{sd}.json"))["params"]
    with get_context("spawn").Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 4) as pool:
        for name, p in gaits.items():
            row = []
            for amp in (0.0, 0.04, 0.08, 0.12):
                sp = np.array([x for x in pool.map(episode, [(p, amp, 800000 + 17 * k) for k in range(24)], chunksize=2) if x is not None]) * 100
                row.append(f"{amp * 100:2.0f} cm: {sp.mean():5.1f} cm/s (stuck {np.mean(sp < 2.0):.2f})")
            print(f"ALLRUG {name:20s} | " + " | ".join(row), flush=True)
    print("ALLRUG_DONE", flush=True)


if __name__ == "__main__":
    main()
