"""VERSION 2 of contour_rnn.py (warm start from its best weights; observation adds per-module contact force, heading change since first touch (IMU-integrable) and time since last contact; 60 s horizon).

Learned contour following: a small recurrent policy chooses one of 8 gaits every 0.5 s from per-module contact (the ORACLE contact mask of the simulator, an upper bound on what the proprioceptive
contact detector provides) plus the mean contact point in the head frame; trained by diagonal CMA-ES on the angle swept around the object (|swept| in 40 s, either direction, clipped at 400 deg, minus a
penalty for almost never touching it). Same scene / start as contour_follow.py (cylinder r 0.06 / 0.12 / 0.18, 0.10 m away, first contact by walking forward).

    python scripts/selfmodel/contour_rnn.py --gens 200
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
ACTIONS = ("forward", "reverse", "left", "right", "turn_left", "turn_right", "arc_left", "arc_right")
NI, NH, NA = 28, 12, len(ACTIONS)
NP = NH * NI + NH * NH + NH + NA * NH + NA
HORIZON = 60.0
HOLD = 10                                                      # ticks per decision (0.5 s)
_C: dict = {}


def unpack(w: np.ndarray):
    i = 0
    Wi = w[i:i + NH * NI].reshape(NH, NI); i += NH * NI
    Wh = w[i:i + NH * NH].reshape(NH, NH); i += NH * NH
    b = w[i:i + NH]; i += NH
    Wo = w[i:i + NA * NH].reshape(NA, NH); i += NA * NH
    bo = w[i:i + NA]
    return Wi, Wh, b, Wo, bo


def run(job: tuple[float, int, list[float]]) -> dict | None:
    r, seed, w = job
    if r not in _C:
        _C.clear(); _C[r] = ObstacleSceneR7(0, obs=(("cyl", 0.0, 0.0, 0.0, r, r),), walls=())
        _C[r].gaits = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
    sc = _C[r]
    Wi, Wh, b, Wo, bo = unpack(np.asarray(w, float))
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    phi = float(rng.uniform(0, 2 * math.pi)); rr = r + 0.10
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
    ang0 = math.atan2(d.xipos[sim.m0_id][1], d.xipos[sim.m0_id][0])
    h, name, angs, cont = np.zeros(NH), "forward", [], []
    last_c = 0
    fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]
    hd0 = math.atan2(fwd0[1], fwd0[0])
    for i in range(int(HORIZON / DT)):
        c = sc.contacts()
        if i % HOLD == 0:
            o = np.zeros(NI)
            o[:11] = c[1].astype(float)
            if c[0] > 0:
                pt = np.asarray(c[2], float)
                o[11], o[12] = np.clip(pt[0] / 0.3, -1, 1), np.clip(pt[1] / 0.3, -1, 1)
            o[13] = 1.0 if c[0] > 0 else 0.0
            o[14:25] = np.clip(np.asarray(c[4], float) / 5.0, 0, 1)
            fwd = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]
            dh = math.atan2(fwd[1], fwd[0]) - hd0
            o[25], o[26] = math.sin(dh), math.cos(dh)
            o[27] = min(i - last_c, 200) / 100.0
            if c[0] > 0:
                last_c = i
            h = np.tanh(Wi @ o + Wh @ h + b)
            name = ACTIONS[int(np.argmax(Wo @ h + bo))]
        sim.step(g.step_named(name), DT)
        hp = d.xipos[sim.m0_id]
        angs.append(math.atan2(hp[1], hp[0])); cont.append(c[0] > 0)
        if not np.isfinite(d.qpos).all():
            return None
    sw = np.unwrap(np.array([ang0] + angs))
    return {"swept_deg": math.degrees(float(sw[-1] - sw[0])), "contact_frac": float(np.mean(cont)), "r": r}


def score(w, pool, seed0=0, n=18):
    res = [x for x in pool.map(run, [(CF.RADII[i % 3], seed0 + 31 * i + 1, list(w)) for i in range(n)]) if x is not None]
    if len(res) < n // 3:
        return -9.0, 0.0, 0.0, 0.0
    sw = np.array([abs(x["swept_deg"]) for x in res]); cf = float(np.mean([x["contact_frac"] for x in res]))
    signed = np.array([x["swept_deg"] for x in res])
    return float(np.mean(np.clip(sw, 0, 400)) / 360 - (0.5 if cf < 0.2 else 0.0)), float(np.mean(sw >= 270)), cf, float(np.mean(np.abs(signed)))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gens", type=int, default=200)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--pop", type=int, default=24)
    a = ap.parse_args()
    w0 = np.array(json.loads(Path("data/selfmodel/contour_rnn2.json").read_text())["best"])         # v2 weights (trained on the overlapping start, generation 110): warm start for the corrected scene
    es = cma.CMAEvolutionStrategy(w0.tolist(), 0.2, {"popsize": a.pop, "seed": 1, "verbose": -9, "CMA_diagonal": True})
    t0, best = time.time(), (-99, None, None)
    with get_context("spawn").Pool(a.workers) as pool:
        for gen in range(a.gens):
            cands = es.ask()
            res = [score(np.array(c), pool, gen * 1013) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], list(cands[i]), res[i])
            if (gen + 1) % 10 == 0:
                print(f"RNNFOLLOW gen {gen + 1}/{a.gens} best {best[0]:+.2f} circumnavigated {best[2][1]:.2f} contact {best[2][2]:.2f} [{time.time() - t0:.0f}s]", flush=True)
                Path("data/selfmodel/contour_rnn2_fixed.json").write_text(json.dumps({"best": best[1], "gen": gen + 1}))
        f1, f2 = score(np.array(best[1]), pool, 900_000, 36), score(np.array(best[1]), pool, 800_000, 36)
        print(f"RNNFOLLOW_DONE FRESH 36 episodes: circumnavigated {f1[1]:.2f} contact {f1[2]:.2f} mean |swept| {f1[3]:.0f} deg | second set {f2[1]:.2f} / {f2[2]:.2f} / {f2[3]:.0f}", flush=True)
        Path("data/selfmodel/contour_rnn2_fixed.json").write_text(json.dumps({"best": best[1], "fresh": f1, "fresh2": f2}))


if __name__ == "__main__":
    main()
