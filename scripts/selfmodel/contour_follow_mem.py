"""Contour following WITH POSITION MEMORY (orbiting): dead-reckon the robot's own pose from the gait table's speeds and a heading estimate, remember where the first touch happened, then ORBIT that spot:
keep the head pointed at it (turn gaits, dead-band `hdb` deg), keep the range (forward / reverse when the estimated distance is off by more than `rdb` m from the touch range), otherwise SIDESTEP (left / right gait).
Imperfect odometry on purpose: a fixed speed-scale error U(0.75, 1.25) per episode and a heading estimate with a 5 deg bias plus a 1 deg per sqrt(s) random walk. The object centre is guessed as touch point + r_guess along the heading.
Scene and measure as contour_follow.py (one cylinder r 0.06 / 0.12 / 0.18, start 0.10 m away; swept angle around the TRUE centre in 40 s, circumnavigated >= 270 deg; contact fraction).

    python scripts/selfmodel/contour_follow_mem.py hand | search
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import cma
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contour_follow as CF  # noqa: E402
from obstacle_sim_r7 import ObstacleSceneR7  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402

DT = 0.05
LO, HI = np.array([8.0, 0.02, 0.05, 1.0]), np.array([45.0, 0.12, 0.20, 3.0])          # hdb (deg), rdb (m), r_guess (m), orbit direction hold time (s)
_C: dict = {}


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def run(job: tuple[float, int, list[float], int]) -> dict | None:
    r, seed, th, direction = job
    if r not in _C:
        _C.clear(); _C[r] = ObstacleSceneR7(0, obs=(("cyl", 0.0, 0.0, 0.0, r, r),), walls=())
        _C[r].gaits = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
    sc = _C[r]
    hdb, rdb, r_guess, _ = th
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    phi = float(rng.uniform(0, 2 * math.pi)); rr = r + 0.10
    hd = phi + math.pi + math.radians(40.0 + float(rng.uniform(-8, 8)))    # the r7 forward gait curves strongly: aim 40 deg off the line to the centre or it misses (calibrated 2026-11-30, 24 of 24 reach contact)
    d.qpos[0], d.qpos[1] = rr * math.cos(phi) - 0.095 * math.cos(hd), rr * math.sin(phi) - 0.095 * math.sin(hd)       # qpos[0:2] is the ROOT frame, 9.5 cm BEHIND the head (fixed 2026-11-30: rr is the HEAD distance)
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())

    def heading() -> float:
        f = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]
        return math.atan2(f[1], f[0])
    for _ in range(int(10.0 / DT)):
        sim.step(g.step_named("forward"), DT)
        if sc.contacts()[0] >= 1:
            break
    else:
        return None
    speed_err = float(rng.uniform(0.75, 1.25)); bias = math.radians(5.0) * float(rng.standard_normal()); walk = 0.0
    est = np.zeros(2)                                              # dead-reckoned position relative to the touch point
    th_est = heading() + bias
    th0 = th_est
    obj = est + (0.06 + r_guess) * np.array([math.cos(th_est), math.sin(th_est)])   # guessed centre (relative to the touch point)
    rng_t = 0.06 + r_guess                                         # touch range from the guessed centre
    ang0 = math.atan2(d.xipos[sim.m0_id][1], d.xipos[sim.m0_id][0])
    angs, cont = [], []
    for i in range(int(40.0 / DT)):
        c = sc.contacts()[0] > 0
        walk += math.radians(1.0) * math.sqrt(DT) * float(rng.standard_normal())
        th_est = heading() + bias + walk
        to = obj - est
        dist = float(np.linalg.norm(to))
        bearing = wrap(math.atan2(to[1], to[0]) - th_est)
        if abs(math.degrees(bearing)) > hdb:
            name = "turn_left" if bearing > 0 else "turn_right"
        elif dist > rng_t + rdb:
            name = "forward"
        elif dist < rng_t - rdb:
            name = "reverse"
        else:
            name = "left" if direction > 0 else "right"
        sim.step(g.step_named(name), DT)
        v = g.table[name]["v"] if name in g.table else np.zeros(3)
        vb = np.array([v[0], v[1]]) * speed_err                     # body-frame velocity from the gait table
        est = est + DT * np.array([math.cos(th_est) * vb[0] - math.sin(th_est) * vb[1], math.sin(th_est) * vb[0] + math.cos(th_est) * vb[1]])
        h = d.xipos[sim.m0_id]
        angs.append(math.atan2(h[1], h[0])); cont.append(c)
        if not np.isfinite(d.qpos).all():
            return None
    sw = np.unwrap(np.array([ang0] + angs))
    return {"swept_deg": direction * math.degrees(float(sw[-1] - sw[0])), "contact_frac": float(np.mean(cont)), "r": r}


def score(th, pool, seed0=0):
    jobs = [(CF.RADII[i % 3], seed0 + 31 * i + 1, th.tolist(), 1 if i % 2 == 0 else -1) for i in range(24)]
    res = [x for x in pool.map(run, jobs) if x is not None]
    if len(res) < 8:
        return -9.0, 0.0, 0.0
    sw = np.array([x["swept_deg"] for x in res]); cf = float(np.mean([x["contact_frac"] for x in res]))
    return float(np.mean(np.clip(sw, -90, 400)) / 360 - (0.3 if cf < 0.2 else 0.0)), float(np.mean(sw >= 270)), cf


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("hand", "search"))
    ap.add_argument("--gens", type=int, default=15)
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    t0 = time.time()
    with get_context("spawn").Pool(a.workers) as pool:
        for name, th in {"hdb 15, rdb 0.05, r_guess 0.12": [15.0, 0.05, 0.12, 2.0], "wider bands": [30.0, 0.08, 0.12, 2.0]}.items():
            s, sr, cf = score(np.array(th), pool, 5000)
            print(f"MEMFOLLOW hand {name:34s} score {s:+.2f} circumnavigated {sr:.2f} contact fraction {cf:.2f}", flush=True)
        if a.mode == "hand":
            return
        es = cma.CMAEvolutionStrategy([0.4, 0.4, 0.5, 0.5], 0.3, {"bounds": [0, 1], "popsize": 12, "seed": 1, "verbose": -9})
        best = (-99, None, None)
        for gen in range(a.gens):
            cands = es.ask()
            res = [score(LO + np.array(c) * (HI - LO), pool, gen * 777) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], (LO + np.array(cands[i]) * (HI - LO)).tolist(), res[i])
            print(f"MEMFOLLOW gen {gen + 1}/{a.gens} best {best[0]:+.2f} circumnavigated {best[2][1]:.2f} contact {best[2][2]:.2f} [{time.time() - t0:.0f}s]", flush=True)
        f1, f2 = score(np.array(best[1]), pool, 900_000), score(np.array(best[1]), pool, 800_000)
        Path("data/selfmodel/contour_follow_mem.json").write_text(json.dumps({"best": best[1], "fresh": f1, "fresh2": f2}, indent=1))
        print(f"MEMFOLLOW_DONE params {np.round(best[1], 2).tolist()} | FRESH circumnavigated {f1[1]:.2f} contact {f1[2]:.2f} score {f1[0]:+.2f} | second fresh set {f2[1]:.2f} / {f2[2]:.2f}", flush=True)


if __name__ == "__main__":
    main()
