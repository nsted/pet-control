"""Step-climbing STRATEGY (owner request 2026-11-30: "a step climbing strategy rather than a step climbing gait ... use its gait to approach the wall, its obstacle detection and exploration to feel the wall, then a
climbing strategy (hoist its head up one level, then lift the rest)"). A phase machine with sensing-triggered transitions; the amount of lift comes from FEELING the step, not from learning one gait per height:

  1 APPROACH  the library forward gait walks at the wall until contact (contact signal: the simulator's contact flag = the proprioceptive contact detector's job, see below).
  2 FEEL      stand straight, raise the head: the lift pose q_up is ramped in (scale s from 0 to 1 over 3 s) while the HEAD still touches the wall face; the scale s* at which the head LOSES contact with the face
              (its top has cleared the edge) is the step-height estimate (s* = 1 if contact is never lost).
  3 PLACE     reach: ramp in the reach pose q_reach (over t_place s) on top of s* x q_up, to put the head over the edge; then lower the head onto the top (lift scale s_hold x s*).
  4 PULL      lift the rest: the pulling gait (CPG 11 parameters) runs on top of the held pose until all modules are on the platform.
Genome (34): CPG 11, start heading, q_up 10, q_reach 10, s_hold, t_place. Learned per height by CMA-ES in a curriculum (proof at 75 % of 16 fresh starts before the next height); the point of the strategy is that the
SAME parameters work across heights because s* adapts: the final table scores one parameter set on every height, including heights not used in learning.
    python scripts/selfmodel/step_strategy.py --workers 8
Contact signal: for now the simulator's head/wall and any-module/wall contacts (privileged); a proprioceptive version (tracking-error and torque signature, the obstacle detector) is the next step.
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
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_curriculum as S  # noqa: E402

from petctl.rl.cpg import CPG, PARAM_BOUNDS, PARAM_NAMES  # noqa: E402

DT, NJ = S.DT, S.NJ
LO = np.array([PARAM_BOUNDS[k][0] for k in PARAM_NAMES] + [-math.pi] + [-1.4] * 20 + [0.0, 0.5])
HI = np.array([PARAM_BOUNDS[k][1] for k in PARAM_NAMES] + [math.pi] + [1.4] * 20 + [1.2, 3.0])
LO[11], HI[11] = -0.5, 0.5                    # start heading: HEAD-ON to the wall (the periodic ladder had drifted to 70-120 deg = sideways)
T_FEEL, T_TOTAL = 3.0, 32.0
LADDER = S.LADDER
_P: dict = {}


def lib_forward() -> np.ndarray:
    if "f" not in _P:
        best = max(glob.glob("data/rl/gait_search/r7/forward_n11_s*.json"), key=lambda f: json.load(open(f))["score"])
        _P["f"] = np.array(json.load(open(best))["params"], float)
    return _P["f"]


def rollout(h: float, x: np.ndarray, dyaw: float, mu: float, log: bool = False, cb=None) -> dict:
    S.MODE["m"] = "up"
    sim, z_rest = S.sim_for(h)
    _, _, mods, stat = S._S[(h, "up")]
    m, d = sim.model, sim.data
    mod_of = {g_: int(m.geom(g_).name[1:]) for g_ in mods}                                    # geom -> module index (0 = head)
    floor = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_type[g] == 0]
    mu0 = m.geom_friction[floor, 0].copy(); m.geom_friction[floor, 0] = mu0 * mu
    try:
        sim.reset()
        yaw = float(x[11]) + dyaw
        d.qpos[0], d.qpos[1] = -0.05, 0.0
        d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        sim.step(np.zeros(NJ), 0.8)
        cpg_app = CPG(NJ, smooth_hz=0.0); cpg_app.reset(lib_forward(), 0.0)
        cpg_pull = CPG(NJ, smooth_hz=0.0); cpg_pull.reset(x[:11], 0.0)
        q_up, q_reach, s_hold, t_place = x[12:22], x[22:32], float(x[32]), float(x[33])
        prev = sim.joint_pos().copy()
        phase, t_ph, s_star, s_cur, seen, lost_ticks, k0 = "approach", 0.0, 1.0, 0.0, False, 0, 99
        best, ok, t_ok, max_x, max_z = 0.0, False, T_TOTAL, -1.0, 0.0
        trace = []
        for i in range(int(T_TOTAL / DT)):
            contacts = [(c.geom1, c.geom2) for c in d.contact[:d.ncon] if (c.geom1 in stat and c.geom2 in mods) or (c.geom2 in stat and c.geom1 in mods)]
            k_set = {mod_of[a_] if a_ in mods else mod_of[b_] for a_, b_ in contacts}
            any_c = len(k_set) > 0
            k_front = min(k_set) if any_c else 99                                                # the front-most module touching the wall (contact LOCATION, what the obstacle detector reports)
            t_ph += DT
            if phase == "approach":
                tgt = cpg_app.step(DT, lib_forward())
                if any_c or t_ph > 14.0:                                                    # approach until contact (any module)
                    phase, t_ph, k0, seen, lost_ticks = "feel", 0.0, k_front, False, 0
            elif phase == "feel":
                s_cur = min(t_ph / T_FEEL, 1.0)
                tgt = s_cur * q_up
                if t_ph < 0.6:
                    tgt = np.zeros(NJ)                                                    # stand straight first (the approach leaves the body curled)
                    s_cur, t_ph_feel0 = 0.0, t_ph
                else:
                    s_cur = min((t_ph - 0.6) / T_FEEL, 1.0)
                    tgt = s_cur * q_up
                    if t_ph < 0.7:
                        k0 = min(k0, k_front)                                                 # front-most contact before the lift starts
                    elif k_front > k0:                                                        # the front of the body has risen off the wall face (contact receded rearwards / lost)
                        lost_ticks += 1
                        seen = True
                    else:
                        lost_ticks = 0
                    if (seen and lost_ticks >= 4) or s_cur >= 1.0:
                        s_star = max(s_cur, 0.05)
                        phase, t_ph = "place", 0.0
            elif phase == "place":
                r = min(t_ph / t_place, 1.0)
                tgt = s_star * q_up + r * q_reach
                if t_ph >= t_place + 0.8:
                    phase, t_ph = "pull", 0.0
            else:
                hold = s_hold * s_star * q_up + q_reach
                tgt = cpg_pull.step(DT, x[:11]) + hold
            prev = prev + np.clip(tgt - prev, -7.0 * DT, 7.0 * DT)
            sim.step(prev, DT)
            if not np.all(np.isfinite(d.qpos)):
                return {"score": -1.0, "success": False}
            p = d.xipos[sim.m0_id:sim.m0_id + 11]
            on = (p[:, 2] > z_rest + 0.7 * h) & (p[:, 0] > 0.36) & (p[:, 0] < 1.34) & (np.abs(p[:, 1]) < 0.6)
            best = max(best, float(on.mean()))
            max_x = max(max_x, float(p[0, 0]))
            near = p[:, 0] > 0.2
            if near.any():
                max_z = max(max_z, float(p[near, 2].max() - z_rest))
            if cb is not None:
                cb(sim, i, phase, s_cur if phase == "feel" else s_star, s_star, k_front if any_c else -1, len(k_set), on.all())
            if log and i % 10 == 0:
                trace.append((round(i * DT, 1), phase, round(float(d.xipos[sim.m0_id, 2] - z_rest) * 100, 1), k_front if any_c else -1, len(k_set)))
            if on.all():
                ok, t_ok = True, i * DT
                break
        shaping = 0.15 * float(np.clip(max_x / 0.36, 0.0, 1.0)) + 0.15 * float(np.clip(max_z / max(h, 0.01), 0.0, 1.0))
        out = {"score": 0.7 * best + shaping + (1.0 + 0.5 * (1 - t_ok / T_TOTAL) if ok else 0.0), "success": ok, "t": t_ok, "s_star": s_star}
        if log:
            out["trace"] = trace
        return out
    finally:
        m.geom_friction[floor, 0] = mu0


def job(a: tuple[float, list[float], float, float]) -> dict:
    h, x, dy, mu = a
    return rollout(h, np.array(x), dy, mu)


def prove(pool, h, x, seed0, n=16):
    res = pool.map(job, [(h, list(x), dy, mu) for dy, mu in S.starts(seed0, n)], chunksize=1)
    sr = float(np.mean([r["success"] for r in res]))
    return sr, sr >= 0.75, float(np.mean([r["s_star"] for r in res]))


def learn(pool, h, start, gens, seed, heights):
    u0 = np.clip((np.array(start) - LO) / (HI - LO), 0.02, 0.98)
    es = cma.CMAEvolutionStrategy(u0.tolist(), 0.12, {"bounds": [0, 1], "popsize": 20, "seed": seed, "verbose": -9})
    hist = []
    for gen in range(gens):
        cands = es.ask()
        if gen == 0:
            cands[0] = u0
        st = S.starts(60000 + seed * 100 + gen, 3)
        jobs = [(heights[(gi + k) % len(heights)], (LO + np.clip(c, 0, 1) * (HI - LO)).tolist(), dy, mu) for gi, c in enumerate(cands) for k, (dy, mu) in enumerate(st)]
        res = pool.map(job, jobs, chunksize=2)
        fit = [float(np.mean([r["score"] for r in res[3 * ci:3 * ci + 3]])) for ci in range(len(cands))]
        es.tell(cands, [-f for f in fit])
        hist += [(fit[ci], (LO + np.clip(c, 0, 1) * (HI - LO)).tolist()) for ci, c in enumerate(cands)]
    pool_c = [list(start), (LO + np.clip(es.result.xfavorite, 0, 1) * (HI - LO)).tolist()] + [p for _, p in sorted(hist, key=lambda t: -t[0])[:5]]
    sel_starts = S.starts(80000 + seed, 12)
    sel = [float(np.mean([r["score"] for r in pool.map(job, [(heights[k % len(heights)], p, dy, mu) for k, (dy, mu) in enumerate(sel_starts)], chunksize=1)])) for p in pool_c]
    return pool_c[int(np.argmax(sel))], max(sel)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--gens", type=int, default=25)
    ap.add_argument("--ladder", type=str, default=",".join(str(x) for x in LADDER))
    ap.add_argument("--resume", action="store_true", help="start from the last passed row of data/selfmodel/step_strategy.json instead of the periodic ladder's gait")
    ap.add_argument("--train-heights", type=str, default="", help="comma-separated heights used for learning (default: the current rung and the previous ones); proof still runs on the rung")
    a = ap.parse_args()
    ladder = [float(x) for x in a.ladder.split(",")]
    cur = list(lib_forward()) + [0.0] + [0.0] * 20 + [0.5, 1.5]                  # the library forward gait as the pulling gait, head-on start, neutral lift / reach poses
    if a.resume:
        old = [r for r in json.loads(Path("data/selfmodel/step_strategy.json").read_text())["rows"] if r["passed"]]
        cur = list(old[-1]["params"])
        print(f"STRAT resume from the last passed row (H = {old[-1]['h'] * 100:.0f} cm)", flush=True)
    t0, rows = time.time(), []
    with get_context("spawn").Pool(a.workers) as pool:
        for si, h in enumerate(ladder):
            sr, ok, ss = prove(pool, h, cur, 100000 + si * 1000)
            print(f"STRAT stage {si + 1} H={h * 100:.0f} cm: prove {sr * 100:.0f}% (mean sensed lift scale s* {ss:.2f}) -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
            attempts = 0
            while not ok and attempts < 2:
                attempts += 1
                heights = [h] + [x for x in ladder[:si][-2:]]
                cur, selv = learn(pool, h, cur, a.gens, seed=si * 10 + attempts, heights=heights)
                sr, ok, ss = prove(pool, h, cur, 200000 + si * 1000 + attempts * 100)
                print(f"STRAT stage {si + 1} H={h * 100:.0f} cm: learning attempt {attempts} (selection {selv:.2f}) -> fresh {sr * 100:.0f}% (s* {ss:.2f}) -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
            rows.append({"h": h, "params": list(cur), "success": sr, "passed": ok})
            Path("data/selfmodel/step_strategy.json").write_text(json.dumps({"rows": rows}, indent=1))
            if not ok:
                print(f"STRAT: LIMIT reached at H = {h * 100:.0f} cm", flush=True)
                break
        reached = [r["h"] for r in rows if r["passed"]]
        print("STRAT final parameter set (the LAST passed rung) on EVERY height of the ladder (16 fresh starts each):", flush=True)
        last = [r for r in rows if r["passed"]][-1]["params"] if reached else cur
        for h in ladder:
            sr, _, ss = prove(pool, h, last, 300000 + int(h * 1000))
            print(f"STRAT_DONE H={h * 100:.0f} cm: success {sr * 100:.0f}% (mean s* {ss:.2f}){' [not in training]' if h not in reached else ''}", flush=True)


if __name__ == "__main__":
    main()
