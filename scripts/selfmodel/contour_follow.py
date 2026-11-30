"""Circumnavigation as contact-driven contour following on the rate-limited gaits (the closed-loop version of the 'slide' probe).

State machine on ONE bit of feedback (is a module touching the object; privileged in this first version, the stage-1 detector supplies it from proprioception) and the remembered side of the object:
  in contact : repeat [forward t_fc s, turn AWAY t_ta s]      (keep a light touch while progressing)
  no contact : repeat [forward t_ff s, turn TOWARD t_tt s]    (re-find the surface)
The side (+1 object on the left of the heading, -1 right) is taken at first contact from the force-weighted contact direction. Gaits: r7 forward / turn_left / turn_right.
Scene: one cylinder (r 0.06 / 0.12 / 0.18) at the origin on flat ground. Measure: angle swept around the cylinder by the head in 40 s after first contact (>= 270 deg = circumnavigated) and the contact fraction.

    python scripts/selfmodel/contour_follow.py hand      # hand-set timings
    python scripts/selfmodel/contour_follow.py search    # CMA-ES over the four timings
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
from obstacle_sim_r7 import ObstacleSceneR7  # noqa: E402
from retreat_search import bearing_side  # noqa: E402

DT = 0.05
LO, HI = np.array([0.2, 0.1, 0.2, 0.1]), np.array([3.0, 2.0, 3.0, 2.0])         # t_fc, t_ta, t_ff, t_tt
RADII = (0.06, 0.12, 0.18)
_C: dict = {}


def run(job: tuple[float, int, list[float]]) -> dict | None:
    r, seed, th = job
    key = r
    if key not in _C:
        _C.clear(); _C[key] = ObstacleSceneR7(0, obs=(("cyl", 0.0, 0.0, 0.0, r, r),), walls=())
    sc = _C[key]
    t_fc, t_ta, t_ff, t_tt = th
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    phi = float(rng.uniform(0, 2 * math.pi))
    rr = r + 0.10                                     # the veering forward gait misses a cylinder from 0.30 m (all hand settings scored -9: fewer than 6 valid episodes)
    x, y = rr * math.cos(phi), rr * math.sin(phi)
    hd = phi + math.pi + math.radians(40.0 + float(rng.uniform(-8, 8)))    # the r7 forward gait curves strongly: aim 40 deg off the line to the centre or it misses (calibrated 2026-11-30, 24 of 24 reach contact)
    d.qpos[0], d.qpos[1] = x - 0.095 * math.cos(hd), y - 0.095 * math.sin(hd)       # qpos[0:2] is the ROOT frame, 9.5 cm BEHIND the head (fixed 2026-11-30: x, y is where the head should be)
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())
    touched = False
    for _ in range(int(10.0 / DT)):
        sim.step(g.step_named("forward"), DT)
        if sc.contacts()[0] >= 1:
            touched = True
            break
    if not touched:
        return None
    side = bearing_side(sc)
    ang0 = math.atan2(d.xipos[sim.m0_id][1], d.xipos[sim.m0_id][0])
    angs, cont = [], []
    t_in_phase, mode_contact, phase_idx = 0.0, True, 0
    for i in range(int(40.0 / DT)):
        c = sc.contacts()[0] > 0
        if c != mode_contact:
            mode_contact, t_in_phase, phase_idx = c, 0.0, 0
        t_fwd, t_turn = (t_fc, t_ta) if c else (t_ff, t_tt)
        turn_gait = ("turn_right" if side > 0 else "turn_left") if c else ("turn_left" if side > 0 else "turn_right")       # away (in contact) / toward (free)
        cyc = t_in_phase % (t_fwd + t_turn)
        name = "forward" if cyc < t_fwd else turn_gait
        sim.step(g.step_named(name), DT)
        t_in_phase += DT
        h = d.xipos[sim.m0_id]
        angs.append(math.atan2(h[1], h[0])); cont.append(c)
        if not np.isfinite(d.qpos).all():
            return None
    swept = np.unwrap(np.array([ang0] + angs))
    total = float(side * (swept[-1] - swept[0]))            # object on the left => counter-clockwise travel around it (positive)
    return {"swept_deg": math.degrees(total), "contact_frac": float(np.mean(cont)), "r": r}


def score(th: np.ndarray, pool, seed0: int = 0) -> tuple[float, float, float]:
    jobs = [(RADII[i % 3], seed0 + 31 * i + 1, th.tolist()) for i in range(18)]
    res = [x for x in pool.map(run, jobs) if x is not None]
    if len(res) < 6:
        return -9.0, 0.0, 0.0
    sw = np.array([x["swept_deg"] for x in res]); cf = float(np.mean([x["contact_frac"] for x in res]))
    return float(np.mean(np.clip(sw, -90, 400)) / 360 - (0.5 if cf < 0.25 else 0.0)), float(np.mean(sw >= 270)), cf


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("hand", "search"))
    ap.add_argument("--gens", type=int, default=20)
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    t0 = time.time()
    with get_context("spawn").Pool(a.workers) as pool:
        for name, th in {"short touch, short seek": [0.8, 0.4, 0.8, 0.4], "long forward": [1.5, 0.4, 1.5, 0.4], "balanced": [1.0, 0.8, 1.0, 0.8]}.items():
            s, sr, cf = score(np.array(th), pool, 5000)
            print(f"CONTOUR hand {name:26s} score {s:+.2f} circumnavigated {sr:.2f} contact fraction {cf:.2f}", flush=True)
        if a.mode == "hand":
            return
        es = cma.CMAEvolutionStrategy([0.5] * 4, 0.3, {"bounds": [0, 1], "popsize": 12, "seed": 1, "verbose": -9})
        best = (-99, None, None)
        for gen in range(a.gens):
            cands = es.ask()
            res = [score(LO + np.array(c) * (HI - LO), pool, gen * 777) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], (LO + np.array(cands[i]) * (HI - LO)).tolist(), res[i])
            print(f"CONTOUR gen {gen + 1}/{a.gens} best {best[0]:+.2f} circumnavigated {best[2][1]:.2f} contact {best[2][2]:.2f} timings {np.round(best[1], 2).tolist()} [{time.time() - t0:.0f}s]", flush=True)
        fin = score(np.array(best[1]), pool, 900_000)
        Path("data/selfmodel/contour_follow.json").write_text(json.dumps({"best": best[1], "search_score": best[0], "fresh": fin}, indent=1))
        print(f"CONTOUR_DONE timings (t_fc, t_ta, t_ff, t_tt) {np.round(best[1], 2).tolist()} | FRESH score {fin[0]:+.2f}, circumnavigated {fin[1]:.2f}, contact {fin[2]:.2f}", flush=True)


if __name__ == "__main__":
    main()
