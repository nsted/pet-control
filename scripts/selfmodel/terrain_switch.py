"""Gait switching on MIXED terrain (flat patches and steep hills): does choosing between the library forward gait and a hill gait along the way beat any fixed gait?

Arena: `generate_terrain(1.0, seed, rolling=True)` relief multiplied by a smooth patch mask w(x, y) (Gaussian-filtered noise, scale about 1 m, smoothstep to 0 = flat / 1 = full hills), 24 s of forward walking from the start disk (net displacement along the start heading, from 4 s to 24 s), through the RUNTIME layer (`R7Gaits`, 1 Hz parameter smoothing, 7 rad/s ramp), so all policies are measured the same way. Policies:
  library   : the flat-tuned library forward gait, fixed
  <hill>    : a terrain-searched forward gait (robust / specialist), fixed
  oracle    : the hill gait where the TRUE patch mask at the body centre is > 0.5, else the library gait (upper bound for a switch; privileged)
    python scripts/selfmodel/terrain_switch.py --hill _robust --workers 8
"""

from __future__ import annotations

import argparse
import dataclasses
import glob
import json
import math
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from r7_gaits import R7Gaits  # noqa: E402

from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402
from petctl.sim.terrain import CELL_M, HALF_M, ROLL_BASE_M, generate_terrain  # noqa: E402

DT = 0.05
SECONDS = 24.0
_S: dict = {}


def mixed_terrain(seed: int):
    """(Terrain, mask) : rolling relief at level 1 inside the patches, flat (baseline height) outside."""
    from scipy import ndimage
    t1 = generate_terrain(1.0, seed, rolling=True)
    rng = np.random.default_rng(seed + 777)
    n = ndimage.gaussian_filter(rng.normal(size=t1.heights.shape), sigma=40)
    n = (n - n.mean()) / (n.std() + 1e-9)
    x = np.clip((n + 0.2) / 0.5, 0, 1)
    w = x * x * (3 - 2 * x)                                                       # smoothstep: about half the area is flat, half is hills
    return dataclasses.replace(t1, heights=ROLL_BASE_M + w * (t1.heights - ROLL_BASE_M)), w


def mask_at(w: np.ndarray, x: float, y: float) -> float:
    ix = int(np.clip(round((x + HALF_M) / CELL_M), 0, w.shape[1] - 1)); iy = int(np.clip(round((y + HALF_M) / CELL_M), 0, w.shape[0] - 1))
    return float(w[iy, ix])


def run(job: tuple[str, int, list[float], list[float]]) -> dict:
    policy, seed, p_hill, p_lib = job
    if "sim" not in _S:
        _S["sim"] = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=generate_terrain(0.0, 0, rolling=True)))
        _S["g"] = R7Gaits(["data/rl/gait_search/r7"])
    sim, g = _S["sim"], _S["g"]
    d = sim.data
    g.table["lib"] = {"params": np.array(p_lib, float), "v": np.zeros(3), "score": 0.0}
    g.table["hill"] = {"params": np.array(p_hill, float), "v": np.zeros(3), "score": 0.0}
    terr, w = mixed_terrain(seed)
    sim.set_terrain(terr)
    sim.step(np.zeros(10), 0.8)
    g.reset(sim.joint_pos())
    fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
    pos, in_hill, hill_ticks = [], [], 0
    for i in range(int(SECONDS / DT)):
        com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
        wm = mask_at(w, com[0], com[1])
        use_hill = {"library": False, "hill": True, "oracle": wm > 0.5}[policy]
        sim.step(g.step_named("hill" if use_hill else "lib"), DT)
        hill_ticks += int(use_hill)
        pos.append(com[:2].copy()); in_hill.append(wm > 0.5)
        if not np.isfinite(d.qpos).all():
            return {"policy": policy, "ok": False}
    k0 = int(4.0 / DT)
    adv = float((pos[-1] - pos[k0]) @ fwd0) / (SECONDS - 4.0)
    return {"policy": policy, "ok": True, "v": adv, "hill_frac": float(np.mean(in_hill)), "use_hill": hill_ticks / int(SECONDS / DT)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hill", default="_robust", help="suffix of data/selfmodel/terrain_gait_forward<suffix>.json")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--n", type=int, default=24)
    a = ap.parse_args()
    p_hill = json.loads(Path(f"data/selfmodel/terrain_gait_forward{a.hill}.json").read_text())["params"]
    p_lib = max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"]
    seeds = [40000 + 7 * k for k in range(a.n)]
    out = {}
    with get_context("spawn").Pool(a.workers) as pool:
        for pol in ("library", "hill", "oracle"):
            res = [r for r in pool.map(run, [(pol, s, p_hill, p_lib) for s in seeds]) if r["ok"]]
            v = np.array([r["v"] for r in res]) * 100
            out[pol] = (float(v.mean()), float(v.std() / math.sqrt(len(v))), float(np.mean([r["use_hill"] for r in res])))
            print(f"SWITCH {a.hill} {pol:8s}: {v.mean():5.1f} +- {v.std() / math.sqrt(len(v)):.1f} cm/s along the heading (hill gait used {out[pol][2] * 100:.0f}% of the time; {np.mean([r['hill_frac'] for r in res]) * 100:.0f}% of the path is hills), n = {len(v)}", flush=True)
    Path(f"data/selfmodel/terrain_switch{a.hill}.json").write_text(json.dumps(out))
    print("SWITCH_DONE", flush=True)


if __name__ == "__main__":
    main()
