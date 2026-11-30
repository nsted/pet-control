"""Contour following with the curved (arc) gaits: the version of contour_follow.py that was a negative result with fixed-rate turning. State machine on the same one-bit contact feedback, but the 'turn' actions are
ARC gaits (forward while turning, radius about 15 cm) instead of in-place spins:
  in contact : cycle [forward t_fc s, arc AWAY t_ta s]     no contact : cycle [forward t_ff s, arc TOWARD t_tt s]
Same scene, start (0.10 m from a cylinder r 0.06 / 0.12 / 0.18), measure (angle swept around the object in 40 s; circumnavigated = >= 270 deg) and CMA-ES as contour_follow.py. Gaits from r7 + r7b.

    python scripts/selfmodel/contour_follow_arc.py hand | search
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
from retreat_search import bearing_side  # noqa: E402

DT = 0.05
_C: dict = {}


def run(job: tuple[float, int, list[float]]) -> dict | None:
    r, seed, th = job
    if r not in _C:
        _C.clear(); _C[r] = ObstacleSceneR7(0, obs=(("cyl", 0.0, 0.0, 0.0, r, r),), walls=())
        _C[r].gaits = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
    sc = _C[r]
    t_fc, t_ta, t_ff, t_tt = th
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    phi = float(rng.uniform(0, 2 * math.pi))
    rr = r + 0.10
    hd = phi + math.pi + math.radians(40.0 + float(rng.uniform(-8, 8)))    # the r7 forward gait curves strongly: aim 40 deg off the line to the centre or it misses (calibrated 2026-11-30, 24 of 24 reach contact)
    d.qpos[0], d.qpos[1] = rr * math.cos(phi) - 0.095 * math.cos(hd), rr * math.sin(phi) - 0.095 * math.sin(hd)       # qpos[0:2] is the ROOT frame, 9.5 cm BEHIND the head (fixed 2026-11-30: rr is the HEAD distance)
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())
    for _ in range(int(10.0 / DT)):
        sim.step(g.step_named("forward"), DT)
        if sc.contacts()[0] >= 1:
            break
    else:
        return None
    side = bearing_side(sc)
    ang0 = math.atan2(d.xipos[sim.m0_id][1], d.xipos[sim.m0_id][0])
    angs, cont = [], []
    t_in, mode_c = 0.0, True
    for i in range(int(40.0 / DT)):
        c = sc.contacts()[0] > 0
        if c != mode_c:
            mode_c, t_in = c, 0.0
        t_f, t_t = (t_fc, t_ta) if c else (t_ff, t_tt)
        away = ("arc_right" if side > 0 else "arc_left")
        toward = ("arc_left" if side > 0 else "arc_right")
        name = "forward" if (t_in % (t_f + t_t)) < t_f else (away if c else toward)
        sim.step(g.step_named(name), DT)
        t_in += DT
        h = d.xipos[sim.m0_id]
        angs.append(math.atan2(h[1], h[0])); cont.append(c)
        if not np.isfinite(d.qpos).all():
            return None
    sw = np.unwrap(np.array([ang0] + angs))
    return {"swept_deg": math.degrees(float(side * (sw[-1] - sw[0]))), "contact_frac": float(np.mean(cont)), "r": r}


def score(th, pool, seed0=0):
    res = [x for x in pool.map(run, [(CF.RADII[i % 3], seed0 + 31 * i + 1, th.tolist()) for i in range(18)]) if x is not None]
    if len(res) < 6:
        return -9.0, 0.0, 0.0
    sw = np.array([x["swept_deg"] for x in res]); cf = float(np.mean([x["contact_frac"] for x in res]))
    return float(np.mean(np.clip(sw, -90, 400)) / 360 - (0.5 if cf < 0.25 else 0.0)), float(np.mean(sw >= 270)), cf


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("hand", "search"))
    ap.add_argument("--gens", type=int, default=20)
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    t0 = time.time()
    with get_context("spawn").Pool(a.workers) as pool:
        for name, th in {"short touch, short seek": [0.8, 0.4, 0.8, 0.4], "balanced": [1.0, 0.8, 1.0, 0.8], "arc-heavy": [0.4, 1.5, 0.4, 1.5]}.items():
            s, sr, cf = score(np.array(th), pool, 5000)
            print(f"ARCFOLLOW hand {name:26s} score {s:+.2f} circumnavigated {sr:.2f} contact fraction {cf:.2f}", flush=True)
        if a.mode == "hand":
            return
        es = cma.CMAEvolutionStrategy([0.5] * 4, 0.3, {"bounds": [0, 1], "popsize": 12, "seed": 1, "verbose": -9})
        best = (-99, None, None)
        for gen in range(a.gens):
            cands = es.ask()
            res = [score(CF.LO + np.array(c) * (CF.HI - CF.LO), pool, gen * 777) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], (CF.LO + np.array(cands[i]) * (CF.HI - CF.LO)).tolist(), res[i])
            print(f"ARCFOLLOW gen {gen + 1}/{a.gens} best {best[0]:+.2f} circumnavigated {best[2][1]:.2f} contact {best[2][2]:.2f} [{time.time() - t0:.0f}s]", flush=True)
        fin = score(np.array(best[1]), pool, 900_000)
        fin2 = score(np.array(best[1]), pool, 800_000)
        Path("data/selfmodel/contour_follow_arc.json").write_text(json.dumps({"best": best[1], "fresh": fin, "fresh2": fin2}, indent=1))
        print(f"ARCFOLLOW_DONE timings {np.round(best[1], 2).tolist()} | FRESH score {fin[0]:+.2f} circumnavigated {fin[1]:.2f} contact {fin[2]:.2f} | second fresh set: circumnavigated {fin2[1]:.2f} contact {fin2[2]:.2f}", flush=True)


if __name__ == "__main__":
    main()
