"""Baseline: the deployable gait library (r7: 7 rad/s ramp, n = 11) on ROLLING terrain (hills and valleys, `generate_terrain(level, seed, **FAMILY[FAMILY_NAME])`: signed three-octave relief, slopes up to 20 deg x level,
peak +-9 cm x level, only the 0.45 m start disk is flat) at increasing difficulty, on terrains the gaits were never tuned on (seeds 5000+). For each gait and level: mean speed along the initial heading
(forward-type gaits: head-first; turn gaits: |yaw rate|), the fraction of episodes that are stuck (speed < 2 cm/s) or flip (tail IMU up.z < 0.2), over 14 s episodes.

    python scripts/selfmodel/terrain_baseline.py --workers 2
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from petctl.rl.gait_eval import build_sim, evaluate_gait
from petctl.sim.terrain import generate_terrain

FAMILY = {"rolling": dict(rolling=True), "dunes": dict(rolling=False, ridges=3.0), "ridges": dict(rolling=True, ridges=1.0), "rings": dict(rolling=True, ridges=2.0)}
FAMILY_NAME = "rolling"
GAITS = ("forward", "reverse", "left", "right", "turn_left", "turn_right")
LEVELS = (0.0, 0.35, 0.7, 1.0)
_S: dict = {}


def library() -> dict[str, list[float]]:
    out = {}
    for o in GAITS:
        best = max((json.load(open(f)) for f in glob.glob(f"data/rl/gait_search/r7/{o}_n11_s*.json")), key=lambda d: d["score"])
        out[o] = best["params"]
    return out


def _init(family: str) -> None:
    global FAMILY_NAME
    FAMILY_NAME = family


def run(job: tuple[str, list[float], float, int]) -> dict:
    name, params, level, seed = job
    if "sim" not in _S:
        _S["sim"] = build_sim(11, terrain=generate_terrain(0.0, 0, **FAMILY[FAMILY_NAME]))
    sim = _S["sim"]
    sim.set_terrain(generate_terrain(level, seed, **FAMILY[FAMILY_NAME]))
    r = evaluate_gait(np.array(params), 11, seconds=14.0, sim=sim, max_target_rate=7.0)
    if not r.ok:
        return {"name": name, "level": level, "ok": False}
    return {"name": name, "level": level, "ok": True, "vx": r.vx, "vy": r.vy, "yaw": r.yaw_rate, "speed": r.speed, "flipped": r.flipped}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--terrains", type=int, default=12)
    ap.add_argument("--family", choices=tuple(FAMILY), default="rolling")
    a = ap.parse_args()
    global FAMILY_NAME
    FAMILY_NAME = a.family
    lib = library()
    jobs = [(n, lib[n], lv, 5000 + 17 * k) for n in GAITS for lv in LEVELS for k in range(a.terrains)]
    with get_context("spawn", ).Pool(a.workers, initializer=_init, initargs=(a.family,)) as pool:
        res = pool.map(run, jobs, chunksize=3)
    Path(f"data/selfmodel/terrain_baseline_{a.family}.json").write_text(json.dumps(res))
    for n in GAITS:
        row = []
        for lv in LEVELS:
            rs = [r for r in res if r["name"] == n and r["level"] == lv and r["ok"]]
            if n.startswith("turn"):
                m = np.mean([abs(r["yaw"]) for r in rs]); unit = "rad/s"
                stuck = np.mean([abs(r["yaw"]) < 0.2 for r in rs])
            else:
                key = "vx" if n in ("forward", "reverse") else "vy"
                m = np.mean([abs(r[key]) * 100 for r in rs]); unit = "cm/s"
                stuck = np.mean([r["speed"] < 0.02 for r in rs])
            fl = np.mean([r["flipped"] for r in rs])
            row.append(f"L{lv:.2f}: {m:5.1f} {unit} stuck {stuck:.2f} flip {fl:.2f}")
        print(f"TERRAIN {a.family} {n:10s} | " + " | ".join(row), flush=True)
    print("TERRAIN_DONE", flush=True)


if __name__ == "__main__":
    main()
