"""Step-climbing curriculum: the robot learns to climb ONTO a step whose height grows only after it has proved itself (owner request 2026-11-30: "learn how to climb steps with increasing heights").

Scene (as scripts/rl/climb_robust.py): a wide platform x in [0.35, 1.35] m, |y| < 0.6 m, height H (cm: 1, 2, 3, 4, 5, 6, 8, 10, 12, 15), the body starts on the floor at x = -0.05 heading +x. A rollout (25 s) succeeds when ALL modules are
on the platform (x in the platform and module centre height above the resting floor height by more than 0.7 H). DESCENT (`--mode down`, owner addition 2026-11-30 "and climbing down steps too"): the robot starts ON the platform (platform x in [-0.65, 0.35], head at x about 0.15, heading +x, lifted by H) and must get ALL modules off the platform (past any edge; module height below the floor-resting height + H + 4 cm) WITHOUT a hard drop: no module moves downward faster than V_MAX = 0.9 m/s (gentle descent); the same ladder, proof and learning rules. Genome: the 11 CPG parameters + the start heading (the forward gait veers). Open-loop CPG at 7 rad/s ramp.
Stage = PROVE the current genome on 16 fresh starts (heading offset U(-0.2, 0.2) rad, floor friction x U(0.9, 1.3)): pass at >= 75 % success; otherwise LEARN (CMA-ES warm start, sigma 0.1, 16 candidates x 4 starts, shaped
score = best fraction of modules on top + reaching + lifting + success bonus, 25 generations, winner chosen on 12 common starts among {start, mean, 5 best}) and PROVE again; two attempts, then the ladder stops (the limit).

    python scripts/selfmodel/step_curriculum.py --workers 8
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import cma
import numpy as np

from petctl.rl.cpg import CPG, PARAM_BOUNDS, PARAM_NAMES
from petctl.sim.model_builder import BuildParams, PetSim

CAP, SECONDS, DT, NJ = 0.5, 25.0, 0.05, 10
LO = np.array([PARAM_BOUNDS[k][0] for k in PARAM_NAMES] + [-math.pi])
HI = np.array([PARAM_BOUNDS[k][1] for k in PARAM_NAMES] + [math.pi])
STAGED = {"on": False}                        # staged family: genome = CPG 11 + start heading + lift pose offset 10 + lift time 1 (a one-shot lift pose added to the CPG targets when the head touches the step / drops over the edge)
LADDER = (0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.10, 0.12, 0.15)
V_MAX = 0.9                                   # m/s: gentle descent = no module moves downward faster than this (the gait itself reaches about 0.7-0.8 on flat ground; a free drop of 15 cm reaches 1.0-1.6)
_S: dict = {}
MODE = {"m": "up"}


def sim_for(h: float) -> tuple[PetSim, float]:
    key = (h, MODE["m"])
    if key not in _S:
        _S.clear()
        cx = 0.85 if MODE["m"] == "up" else -0.15
        sim = PetSim(BuildParams(n_modules=11, cap_nm=(CAP,) * NJ, dt=0.004, obstacles=(("box", cx, 0.0, 0.0, 0.5, 0.6),), extra={"obstacle_half_h": h / 2}))
        sim.reset(); sim.data.qpos[0], sim.data.qpos[1] = 0.0, 2.0                     # clear of the platform: the floor-resting module height
        sim.step(np.zeros(NJ), 0.8)
        z_rest = float(np.median(sim.data.xipos[sim.m0_id:sim.m0_id + 11, 2]))
        mods = {g_ for g_ in range(sim.model.ngeom) if sim.model.geom(g_).name[:1] == "g" and sim.model.geom(g_).name[1:].isdigit()}
        stat = {g_ for g_ in range(sim.model.ngeom) if sim.model.geom(g_).name.startswith("obs")}
        _S[key] = (sim, z_rest, mods, stat)
    return _S[key][:2]


def rollout(h: float, x: np.ndarray, dyaw: float, mu: float) -> dict:
    sim, z_rest = sim_for(h)
    _, _, mods, stat = _S[(h, MODE["m"])]
    floor = [g for g in range(sim.model.ngeom) if sim.model.geom_bodyid[g] == 0 and sim.model.geom_type[g] == 0]
    mu0 = sim.model.geom_friction[floor, 0].copy()
    sim.model.geom_friction[floor, 0] = mu0 * mu
    try:
        sim.reset()
        d = sim.data
        yaw = float(x[11] if len(x) > 12 else x[-1]) + dyaw
        down = MODE["m"] == "down"
        d.qpos[0], d.qpos[1] = (0.05 if down else -0.05), 0.0
        d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        if down:
            d.qpos[2] += h + 0.004                                          # start on top of the platform
        sim.step(np.zeros(NJ), 0.8)
        staged = len(x) > 12
        q_lift, t_lift, t_trig = (x[12:22], float(x[22]), None) if staged else (None, 0.0, None)
        cpg = CPG(NJ, smooth_hz=0.0)
        cpg.reset(x[:11] if staged else x[:-1], 0.0)
        prev = sim.joint_pos().copy()
        best, ok, t_ok, max_x, max_z = 0.0, False, SECONDS, -1.0, 0.0
        vz_min, p_prev = 0.0, d.xipos[sim.m0_id:sim.m0_id + 11, 2].copy()
        for i in range(int(SECONDS / DT)):
            if staged:
                tgt = cpg.step(DT, x[:11])
                if t_trig is None and i * DT > 1.0:
                    if down:
                        trig = float(d.xipos[sim.m0_id, 2]) < z_rest + 0.6 * h and float(d.xipos[sim.m0_id, 0]) > 0.15
                    else:
                        trig = any((c.geom1 in stat and c.geom2 in mods) or (c.geom2 in stat and c.geom1 in mods) for c in d.contact[:d.ncon])
                    if trig:
                        t_trig = i * DT
                if t_trig is not None:
                    u = i * DT - t_trig                                                   # ramp in over 0.5 s, hold t_lift, ramp out over 0.5 s, one shot
                    gate = u / 0.5 if u < 0.5 else (1.0 if u < 0.5 + t_lift else max(0.0, 1.0 - (u - 0.5 - t_lift) / 0.5))
                    tgt = tgt + gate * q_lift
            else:
                tgt = cpg.step(DT, x[:-1])
            prev = prev + np.clip(tgt - prev, -7.0 * DT, 7.0 * DT)
            sim.step(prev, DT)
            if not np.all(np.isfinite(d.qpos)):
                return {"score": -1.0, "success": False}
            p = d.xipos[sim.m0_id:sim.m0_id + 11]
            vz_min = min(vz_min, float(((p[:, 2] - p_prev) / DT).min())); p_prev = p[:, 2].copy()
            if down:
                off = (p[:, 0] > 0.37) | (p[:, 0] < -0.67) | (np.abs(p[:, 1]) > 0.62)                    # outside the platform footprint (any edge)
                on = off & (p[:, 2] < z_rest + h + 0.04)                                                # (the moving body lifts parts of itself: no tight height test)
                best = max(best, float(on.mean()))
                max_x = max(max_x, float(p[0, 0]))
                max_z = max(max_z, 0.0)
            else:
                on = (p[:, 2] > z_rest + 0.7 * h) & (p[:, 0] > 0.36) & (p[:, 0] < 1.34) & (np.abs(p[:, 1]) < 0.6)
                best = max(best, float(on.mean()))
                max_x = max(max_x, float(p[0, 0]))
                near = p[:, 0] > 0.2
                if near.any():
                    max_z = max(max_z, float(p[near, 2].max() - z_rest))
            if on.all():
                ok, t_ok = (not down) or vz_min > -V_MAX, i * DT
                break
        if down:
            shaping = 0.3 * float(np.clip((max_x - 0.15) / 0.22, 0.0, 1.0))                              # head reaches and passes the edge
        else:
            shaping = 0.15 * float(np.clip(max_x / 0.36, 0.0, 1.0)) + 0.15 * float(np.clip(max_z / max(h, 0.01), 0.0, 1.0))
        drop_pen = 0.4 * float(np.clip((-vz_min - V_MAX) / V_MAX, 0.0, 1.0)) if down else 0.0                  # descent: penalise hard drops (gives the search a gradient towards gentle)
        return {"score": 0.7 * best + shaping - drop_pen + (1.0 + 0.5 * (1 - t_ok / SECONDS) if ok else 0.0), "success": ok, "t": t_ok, "vz_min": vz_min}
    finally:
        sim.model.geom_friction[floor, 0] = mu0


def _init(mode: str) -> None:
    MODE["m"] = mode


def job(args: tuple[float, list[float], float, float]) -> dict:
    h, x, dyaw, mu = args
    return rollout(h, np.array(x), dyaw, mu)


def starts(seed0: int, n: int) -> list[tuple[float, float]]:
    rng = np.random.default_rng(seed0)
    return [(float(rng.uniform(-0.2, 0.2)), float(rng.uniform(0.9, 1.3))) for _ in range(n)]


def prove(pool, h, x, seed0, n=16):
    res = pool.map(job, [(h, list(x), dy, mu) for dy, mu in starts(seed0, n)], chunksize=1)
    sr = float(np.mean([r["success"] for r in res]))
    return sr, sr >= 0.75


def learn(pool, h, start, gens, seed):
    u0 = np.clip((np.array(start) - LO) / (HI - LO), 0.02, 0.98)
    es = cma.CMAEvolutionStrategy(u0.tolist(), 0.1, {"bounds": [0, 1], "popsize": 16, "seed": seed, "verbose": -9})
    hist = []
    for gen in range(gens):
        cands = es.ask()
        if gen == 0:
            cands[0] = u0
        st = starts(60000 + seed * 100 + gen, 4)
        jobs = [(h, (LO + np.clip(c, 0, 1) * (HI - LO)).tolist(), dy, mu) for c in cands for dy, mu in st]
        res = pool.map(job, jobs, chunksize=2)
        fit = [float(np.mean([r["score"] for r in res[4 * ci:4 * ci + 4]])) for ci in range(len(cands))]
        es.tell(cands, [-f for f in fit])
        hist += [(fit[ci], (LO + np.clip(c, 0, 1) * (HI - LO)).tolist()) for ci, c in enumerate(cands)]
    pool_c = [list(start), (LO + np.clip(es.result.xfavorite, 0, 1) * (HI - LO)).tolist()] + [p for _, p in sorted(hist, key=lambda t: -t[0])[:5]]
    sel_starts = starts(80000 + seed, 12)
    sel = [float(np.mean([r["score"] for r in pool.map(job, [(h, p, dy, mu) for dy, mu in sel_starts], chunksize=1)])) for p in pool_c]
    return pool_c[int(np.argmax(sel))], max(sel)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--gens", type=int, default=25)
    ap.add_argument("--mode", choices=("up", "down"), default="up")
    ap.add_argument("--family", choices=("periodic", "staged"), default="periodic", help="staged = periodic CPG + a one-shot lift pose triggered by the head touching the step (up) or dropping over the edge (down); warm start from the periodic ladder's last passed row")
    ap.add_argument("--ladder", type=str, default=",".join(str(x) for x in LADDER))
    a = ap.parse_args()
    ladder = [float(x) for x in a.ladder.split(",")]
    MODE["m"] = a.mode
    global LO, HI
    suffix = ""
    if a.family == "staged":
        LO = np.concatenate([LO, [-1.4] * 10, [0.0]]); HI = np.concatenate([HI, [1.4] * 10, [4.0]]); suffix = "_staged"
    lib = json.load(open(max(glob.glob("data/rl/gait_search/r7/forward_n11_s*.json"), key=lambda f: json.load(open(f))["score"])))["params"]
    cur, rows, t0 = list(lib) + [0.0], [], time.time()
    if a.family == "staged":
        prior = [r for r in json.loads(Path(f"data/selfmodel/step_curriculum_{a.mode}.json").read_text())["rows"] if r["passed"]]
        cur = list(prior[-1]["params"]) + [0.0] * 10 + [0.0]                 # last passed periodic gait + a neutral (zero) lift pose, zero lift time
        print(f"STEP staged warm start from the periodic ladder's last passed row (H = {prior[-1]['h'] * 100:.0f} cm)", flush=True)
    with get_context("spawn").Pool(a.workers, initializer=_init, initargs=(a.mode,)) as pool:
        for si, h in enumerate(ladder):
            sr, ok = prove(pool, h, cur, 100000 + si * 1000)
            print(f"STEP {a.mode}{suffix} stage {si + 1} H={h * 100:.0f} cm: prove current gait {sr * 100:.0f}% -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
            attempts = 0
            while not ok and attempts < 2:
                attempts += 1
                cur, selv = learn(pool, h, cur, a.gens, seed=si * 10 + attempts)
                sr, ok = prove(pool, h, cur, 200000 + si * 1000 + attempts * 100)
                print(f"STEP {a.mode}{suffix} stage {si + 1} H={h * 100:.0f} cm: learning attempt {attempts} (selection score {selv:.2f}) -> fresh success {sr * 100:.0f}% -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
            rows.append({"h": h, "params": list(cur), "success": sr, "passed": ok})
            Path(f"data/selfmodel/step_curriculum_{a.mode}{suffix}.json").write_text(json.dumps({"rows": rows, "library": lib}, indent=1))
            if not ok:
                print(f"STEP {a.mode}{suffix}: LIMIT reached at H = {h * 100:.0f} cm", flush=True)
                break
        print(f"STEP_DONE {a.mode}{suffix} " + "; ".join(f"{r['h'] * 100:.0f} cm {r['success'] * 100:.0f}%" for r in rows), flush=True)


if __name__ == "__main__":
    main()
