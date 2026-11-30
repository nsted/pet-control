"""Stage 3 of the ledge / obstacle behaviour: learn HOW TO BACK AWAY. CMA-ES over a small retreat policy on the rate-limited gaits (r7_gaits.py), in the obstacle arenas.

Episode: the robot starts 0.18 m from a random obstacle facing it and walks forward (r7 forward gait) until FIRST CONTACT (start 0.18 m from the surface: the forward gait veers, from 0.45 m only 30 % of starts made contact). Then the retreat policy runs:
   reverse for t_rev s at rev_scale x 0.14 m/s  ->  turn AWAY from the touching side at turn_rate rad/s for t_turn s  ->  walk forward again for 6 s.
The touching side comes from the force-weighted contact direction (privileged in this first version; the contact-location layer gives it with 94 % reliability when it commits to a side).
Success (v3, replaces 'no contact at all in the last 3 s of walking on', which counted touching ANY other object in a cluttered arena as a failed retreat): at the end of the back-off + turn the head is >= 0.20 m from the touched obstacle's surface, faces away from it (> 100 deg between the heading and the direction to the obstacle) and is not in contact. Score = success rate - 0.03 x (t_rev + t_turn). Baselines: nothing, reverse only, turn only, reverse + turn.

    python scripts/selfmodel/retreat_search.py baselines
    python scripts/selfmodel/retreat_search.py search --gens 25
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

DT = 0.05
LAYOUTS = list(range(100, 108))                  # arenas not used for the detectors
N_EP = 24
LO = np.array([0.0, 0.2, -0.6, 0.0])             # t_rev, rev_scale, turn_rate (sign: + = away), t_turn
HI = np.array([4.0, 1.0, 0.6, 4.0])
_C: dict = {}


def bearing_side(sc: ObstacleSceneR7) -> float:
    """+1 if the obstacle is on the left of the head's heading, -1 right (force-weighted contact direction)."""
    d = sc.sim.data
    _, mask, _, U, FN = sc.contacts()
    v = (U * FN[:, None]).sum(0)
    R = d.xmat[sc.sim.m0_id].reshape(3, 3)
    h = R[:, 0]
    cross = h[0] * v[1] - h[1] * v[0]
    return 1.0 if cross >= 0 else -1.0


def episode(job: tuple[int, int, list[float]]) -> dict | None:
    lay, seed, theta = job
    if lay not in _C:
        _C.clear(); _C[lay] = ObstacleSceneR7(lay)
    sc = _C[lay]
    t_rev, rev_scale, turn_rate, t_turn = theta
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    sim.model.geom_friction[sc.floor_geoms, 0] = sc.floor_mu0 * float(rng.uniform(0.9, 1.3))
    if not sc.obs:
        return None
    o = sc.obs[int(rng.integers(0, len(sc.obs)))]
    phi = float(rng.uniform(0, 2 * math.pi))
    r = max(o[4], o[5]) + 0.18
    x, y = o[1] + r * math.cos(phi), o[2] + r * math.sin(phi)
    if not sc.clear(x, y, margin=0.0):
        return None
    hd = phi + math.pi + math.radians(float(rng.uniform(-15, 15)))
    d.qpos[0], d.qpos[1] = x, y
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())
    fwd = np.array([0.14, 0.0, 0.0])
    tgt, touched = sim.joint_pos().copy(), False
    for _ in range(int(8.0 / DT)):
        tgt = g.step(fwd); sim.step(tgt, DT)
        if sc.contacts()[0] >= 1:
            touched = True
            break
    if not touched:
        return None
    side = bearing_side(sc)
    turn_cmd = np.array([0.0, 0.0, -side * turn_rate])
    seq = [(np.array([-0.14 * rev_scale, 0.0, 0.0]), t_rev), (turn_cmd, t_turn), (fwd, 0.0)]
    contact_after = []
    for cmd, dur in seq:
        for _ in range(int(round(dur / DT))):
            tgt = g.step(cmd); sim.step(tgt, DT)
            contact_after.append(sc.contacts()[0] > 0)
            if not np.isfinite(d.qpos).all():
                return None
        if cmd is not fwd and cmd is seq[1][0]:                              # end of the turn phase: score the retreat itself
            head = d.xipos[sc.sim.m0_id][:2]
            dist = float(np.hypot(head[0] - o[1], head[1] - o[2]) - max(o[4], o[5]))
            h = d.xmat[sc.sim.m0_id].reshape(3, 3)[:, 0][:2]
            to_obj = np.array([o[1], o[2]]) - head
            ang = math.degrees(math.acos(float(np.clip(h @ to_obj / (np.linalg.norm(h) * np.linalg.norm(to_obj) + 1e-9), -1, 1))))
            ok = dist >= 0.20 and ang > 100.0 and not contact_after[-1]
            return {"success": bool(ok), "dist": dist, "facing_deg": ang, "contact_frac": float(np.mean(contact_after)), "lay": lay}
    return None


def score(theta: np.ndarray, pool, seed0: int = 0) -> tuple[float, float, int]:
    jobs = [(LAYOUTS[i % len(LAYOUTS)], seed0 + 17 * i + 1, theta.tolist()) for i in range(N_EP * 3)]
    res = [r for r in pool.map(episode, jobs) if r is not None]
    if len(res) < 6:
        return -1.0, 0.0, len(res)
    sr = float(np.mean([r["success"] for r in res]))
    return sr - 0.03 * (theta[0] + theta[3]), sr, len(res)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("baselines", "search"))
    ap.add_argument("--gens", type=int, default=15)
    ap.add_argument("--pop", type=int, default=10)
    ap.add_argument("--workers", type=int, default=5)
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/retreat_search_v3.json"))
    a = ap.parse_args()
    t0 = time.time()
    with get_context("spawn").Pool(a.workers) as pool:
        base = {"none (keep going)": [0.0, 0.5, 0.0, 0.0], "reverse 2 s": [2.0, 0.6, 0.0, 0.0], "turn away 2 s": [0.0, 0.5, 0.4, 2.0], "reverse 1.5 s + turn away 1.5 s": [1.5, 0.6, 0.4, 1.5],
                "turn TOWARD 2 s (wrong way)": [0.0, 0.5, -0.4, 2.0]}
        out = {"baselines": {}}
        for name, th in base.items():
            sc, sr, n = score(np.array(th), pool, seed0=5000)
            out["baselines"][name] = {"theta": th, "score": sc, "success_rate": sr, "episodes": n}
            print(f"RETREAT baseline {name:34s} success {sr:.2f} (n={n}) score {sc:+.2f}", flush=True)
        if a.mode == "baselines":
            return
        es = cma.CMAEvolutionStrategy([0.5] * 4, 0.3, {"bounds": [0, 1], "popsize": a.pop, "seed": 1, "verbose": -9})
        best, hist = (-9, None, None), []
        for gen in range(a.gens):
            cands = es.ask()
            res = [score(LO + np.array(c) * (HI - LO), pool, seed0=gen * 1000) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], (LO + np.array(cands[i]) * (HI - LO)).tolist(), res[i][1])
            hist.append({"gen": gen, "best": best[0], "gen_best": res[i][0]})
            print(f"RETREAT gen {gen + 1}/{a.gens} best score {best[0]:+.2f} (success {best[2]:.2f}) theta {np.round(best[1], 2).tolist()} [{time.time() - t0:.0f}s]", flush=True)
        fin = score(np.array(best[1]), pool, seed0=900_000)
        out.update(best_theta=best[1], search_score=best[0], fresh_score=fin[0], fresh_success=fin[1], fresh_n=fin[2], history=hist)
        a.out.write_text(json.dumps(out, indent=1))
        print(f"RETREAT_DONE best theta (t_rev, rev_scale, turn_rate, t_turn) {np.round(best[1], 2).tolist()} | search success {best[2]:.2f} | FRESH success {fin[1]:.2f} (n={fin[2]}) | baselines: " +
              ", ".join(f"{k} {v['success_rate']:.2f}" for k, v in out["baselines"].items()), flush=True)


if __name__ == "__main__":
    main()
