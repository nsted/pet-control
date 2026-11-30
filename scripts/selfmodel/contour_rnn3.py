"""TOUCH-ONLY contour following (owner 2026-11-30: the robot navigates only by contact and its own proprioception, except during initial gait development).

A recurrent policy picks one of 8 gaits every 0.5 s. Inputs (40): per-module contact flags (11; the contact detector's location output, the simulator's mask is the stand-in), joint tracking errors (10), joint torques (10), the
previous action (8, efference copy), time since the last contact (1, internal clock). NOT given: world heading / any compass, the contact point's geometry, solver contact forces, the object's position.
Fitness (diagonal CMA-ES): mean swept angle around the origin with the cylinder (clip 0-400 deg) minus HALF the mean swept angle of the SAME starts with the cylinder moved away (so circling that does not depend on the
object earns nothing), plus a bonus 0.5 x min(contact fraction, 0.5) (added after the first run stalled: with no compass the fitness was flat). Start: 10 cm from the cylinder, aimed 40 +- 20 deg off the line (set-up, as in gait development), 60 s horizon.
    python scripts/selfmodel/contour_rnn3.py --gens 80 --workers 4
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

DT, HOLD, HORIZON = 0.05, 10, 60.0
ACTIONS = ("forward", "reverse", "left", "right", "turn_left", "turn_right", "arc_left", "arc_right")
NJ, NI, NH, NA = 10, 11 + 10 + 10 + 8 + 1, 16, len(ACTIONS)
NP = NH * NI + NH * NH + NH + NA * NH + NA
_SC: dict = {}


def unpack(w):
    i = 0
    Wi = w[i:i + NH * NI].reshape(NH, NI); i += NH * NI
    Wh = w[i:i + NH * NH].reshape(NH, NH); i += NH * NH
    b = w[i:i + NH]; i += NH
    Wo = w[i:i + NA * NH].reshape(NA, NH); i += NA * NH
    return Wi, Wh, b, Wo, w[i:i + NA]


def scene(r: float, with_cyl: bool):
    key = (r, with_cyl)
    if key not in _SC:
        if len(_SC) > 6:
            _SC.clear()
        sc = ObstacleSceneR7(0, obs=(("cyl", 0.0 if with_cyl else 6.0, 0.0, 0.0, r, r),), walls=())
        sc.gaits = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
        _SC[key] = sc
    return _SC[key]


def episode(r, seed, w, with_cyl, t_pre_ticks=None, blind=False, cb=None):
    """(swept deg, contact fraction, pre-walk ticks) or None."""
    sc = scene(r, with_cyl)
    Wi, Wh, b, Wo, bo = unpack(np.asarray(w, float))
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    phi = float(rng.uniform(0, 2 * math.pi)); rr = r + 0.10
    hd = phi + math.pi + math.radians(40.0 + float(rng.uniform(-20, 20)))
    d.qpos[0], d.qpos[1] = rr * math.cos(phi) - 0.095 * math.cos(hd), rr * math.sin(phi) - 0.095 * math.sin(hd)
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())
    n_pre = 0
    if with_cyl:
        for n_pre in range(1, int(10.0 / DT) + 1):
            sim.step(g.step_named("forward"), DT)
            if sc.contacts()[0] >= 1:
                break
        else:
            return None
    else:
        for n_pre in range(1, (t_pre_ticks or int(3.0 / DT)) + 1):
            sim.step(g.step_named("forward"), DT)
    ang0 = math.atan2(d.xipos[sim.m0_id][1], d.xipos[sim.m0_id][0])
    h, ai, angs, cont, last_c, tgt = np.zeros(NH), 0, [], [], 0, sim.joint_pos().copy()
    for i in range(int(HORIZON / DT)):
        c = sc.contacts()
        if i % HOLD == 0:
            o = np.zeros(NI)
            if not blind:
                o[:11] = c[1].astype(float)
                o[11:21] = np.clip((tgt - sim.joint_pos()) / 0.9, -1, 1)
                o[21:31] = np.clip(sim.joint_torque() / 0.5, -1, 1)
            o[31 + ai] = 1.0
            o[39] = 1.0 if blind else min(i - last_c, 200) / 100.0
            if c[0] > 0:
                last_c = i
            h = np.tanh(Wi @ o + Wh @ h + b)
            ai = int(np.argmax(Wo @ h + bo))
        tgt = g.step_named(ACTIONS[ai])
        sim.step(tgt, DT)
        hp = d.xipos[sim.m0_id]
        angs.append(math.atan2(hp[1], hp[0])); cont.append(c[0] > 0)
        if cb is not None:
            cb(sc, i, ACTIONS[ai], c[0] > 0, abs(math.degrees(float(np.unwrap(np.array([ang0] + angs))[-1] - ang0))))
        if not np.isfinite(d.qpos).all():
            return None
    sw = np.unwrap(np.array([ang0] + angs))
    return abs(math.degrees(float(sw[-1] - sw[0]))), float(np.mean(cont)), n_pre


def pair(job):
    r, seed, w, blind = job
    a = episode(r, seed, w, True, blind=blind)
    if a is None:
        return None
    b = episode(r, seed, w, False, t_pre_ticks=a[2], blind=blind)
    return {"with": a[0], "without": b[0] if b else 0.0, "contact": a[1], "r": r}


def score(w, pool, seed0=0, n=9):
    res = [x for x in pool.map(pair, [(CF.RADII[i % 3], seed0 + 31 * i + 1, list(w), False) for i in range(n)]) if x is not None]
    if len(res) < 3:
        return -9.0, 0.0, 0.0, 0.0
    sw, so = np.array([x["with"] for x in res]), np.array([x["without"] for x in res]); cf = float(np.mean([x["contact"] for x in res]))
    return float((np.mean(np.clip(sw, 0, 400)) - 0.5 * np.mean(np.clip(so, 0, 400))) / 360 + 0.5 * min(cf, 0.5)), float(np.mean(sw >= 270)), cf, float(np.mean(so))      # + a capped bonus for staying in touch (without it the fitness is flat: random candidates barely touch the object)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gens", type=int, default=80)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--pop", type=int, default=16)
    a = ap.parse_args()
    w0 = np.zeros(NP); w0[NP - NA:][0] = 1.0
    es = cma.CMAEvolutionStrategy(w0.tolist(), 0.5, {"popsize": a.pop, "seed": 1, "verbose": -9, "CMA_diagonal": True})
    t0, best = time.time(), (-99, None, None)
    with get_context("spawn").Pool(a.workers) as pool:
        for gen in range(a.gens):
            cands = es.ask()
            res = [score(np.array(c), pool, gen * 1013) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], list(cands[i]), res[i])
            if (gen + 1) % 5 == 0:
                print(f"TOUCH gen {gen + 1}/{a.gens} best {best[0]:+.2f} (>=270: {best[2][1]:.2f}, contact {best[2][2]:.2f}, sweep without cylinder {best[2][3]:.0f} deg) [{time.time() - t0:.0f}s]", flush=True)
                Path("data/selfmodel/contour_rnn3.json").write_text(json.dumps({"best": best[1], "gen": gen + 1}))
        w = np.array(best[1])
        for tag, blind in (("policy", False), ("blind (no sensors)", True)):
            res = [x for x in pool.map(pair, [(CF.RADII[i % 3], seed0 + 31 * i + 1, list(w), blind) for seed0 in (900_000, 800_000) for i in range(18)]) if x is not None]
            sw, so = np.array([x["with"] for x in res]), np.array([x["without"] for x in res])
            print(f"TOUCH_DONE FRESH {tag:20s}: >= 270 deg in {np.mean(sw >= 270) * 100:3.0f}% of {len(sw)} | mean swept {sw.mean():4.0f} deg | without the cylinder {so.mean():4.0f} deg | contact {np.mean([x['contact'] for x in res]):.2f}", flush=True)
        Path("data/selfmodel/contour_rnn3.json").write_text(json.dumps({"best": best[1], "final": True}))


if __name__ == "__main__":
    main()
