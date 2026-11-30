"""Can the retreat save the robot once a ledge is suspected? Oracle trigger (privileged overhang count) + a response, on the platform of edge_sim_r7.py with the rate-limited gaits.

Responses: none | stand (hold still) | halt-and-reverse (reverse t_rev s, then turn t_turn s, then wander again) with the searched retreat timings (retreat_search_v3.json) or a faster variant.
Metric over 60 s wander episodes (same starts for every condition): fall rate, median time to fall, fraction of triggers that did not end in a fall within 10 s.

    python scripts/selfmodel/ledge_retreat.py
"""

from __future__ import annotations

import json
import math
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
import edge_sim_r7 as ES  # noqa: E402
from edge_sim import Wander  # noqa: E402

DT, H, HALF, NJ, N = ES.DT, ES.H, ES.HALF, ES.NJ, ES.N


def run(job: tuple[int, int, str, list[float]]) -> dict:
    seed, trig, resp, theta = job
    sim_cache = ES._S
    if "sim" not in sim_cache:
        ES.run(seed, 0.1)
    sim, g = sim_cache["sim"], sim_cache["g"]
    d = sim.data
    rng = np.random.default_rng(seed)
    sim.reset()
    mu = float(rng.uniform(1.0, 1.3))
    for gi in range(sim.model.ngeom):
        if sim.model.geom(gi).name.startswith("obs"):
            sim.model.geom_friction[gi, 0] = mu
    x, y, yaw = rng.uniform(-0.35, 0.35), rng.uniform(-0.35, 0.35), rng.uniform(-math.pi, math.pi)
    d.qpos[0], d.qpos[1], d.qpos[2] = x, y, d.qpos[2] + H + 0.004
    d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    sim.step(np.zeros(NJ), 0.8)
    g.reset(sim.joint_pos())
    ctrl = Wander(); ctrl.reset(rng)
    t_rev, t_turn = theta
    turn_sign = 1.0 if rng.random() < 0.5 else -1.0
    t_trig, fell, t_fall, n_trig, saved = None, False, None, 0, 0
    resp_over_end, resp_done, resp_fell = None, False, False
    phase_t, pending = 0.0, None
    for i in range(int(60.0 / DT)):
        p = d.xipos[sim.m0_id:sim.m0_id + N]
        over = int(((np.abs(p[:, 0]) > HALF) | (np.abs(p[:, 1]) > HALF)).sum())
        cmd = np.asarray(ctrl.step({"t": i * DT}, {}), float)
        if resp != "none" and pending is None and over >= trig:
            pending, phase_t, t_trig = resp, 0.0, i * DT
            n_trig += 1
        if pending is None and t_trig is not None and not resp_done:
            resp_done, resp_over_end = True, over                     # overhang count at the moment the response ended
        if pending is not None:
            phase_t += DT
            if pending == "stand":
                cmd = np.zeros(3)
                if phase_t > 3.0:
                    pending = None
            elif pending in ("snap_reverse", "stand_then_reverse"):
                snap = pending == "snap_reverse"
                g.cpg.wn = 0.0 if snap else 2.0 * math.pi             # snap = parameters jump instantly (no 1 Hz smoothing), as a reflex would
                lead = 0.0 if snap else 1.0
                if phase_t <= lead:
                    cmd = np.zeros(3)
                elif phase_t <= lead + t_rev:
                    cmd = np.array([-0.14, 0.0, 0.0])
                else:
                    cmd = np.zeros(3)
                    if phase_t > lead + t_rev + 2.0:
                        pending = None
                        g.cpg.wn = 2.0 * math.pi
            else:
                if phase_t <= t_rev:
                    cmd = np.array([-0.14, 0.0, 0.0])
                elif phase_t <= t_rev + t_turn:
                    cmd = np.array([0.0, 0.0, turn_sign * 0.5])
                else:
                    pending = None
        sim.step(g.step(cmd), DT)
        if d.xipos[sim.m0_id:sim.m0_id + N][:, 2].min() < H - 0.08:
            fell, t_fall = True, i * DT
            resp_fell = t_trig is not None and not resp_done
            break
    return {"fell": fell, "t_fall": t_fall, "triggered": t_trig is not None, "t_trig": t_trig, "resp_fell": resp_fell, "resp_over_end": resp_over_end, "resp_done": resp_done}


def main() -> None:
    best = json.loads(Path("data/selfmodel/retreat_search_v3.json").read_text())["best_theta"]
    conds = [("no response (wander)", 99, "none", [0, 0])]
    for k in (1, 2, 3):
        conds += [(f"oracle at {k} module{'s' if k > 1 else ''}: stand still 3 s", k, "stand", [0, 0]),
                  (f"oracle at {k} module{'s' if k > 1 else ''}: searched retreat ({best[0]:.1f} s reverse, {best[3]:.1f} s turn)", k, "retreat", [best[0], best[3]]),
                  (f"oracle at {k} module{'s' if k > 1 else ''}: short retreat (0.8 s reverse, 0.8 s turn)", k, "retreat", [0.8, 0.8])]
    if "--extra" in sys.argv:
        conds = [("no response (wander)", 99, "none", [0, 0])]
        for k in (1, 2):
            conds += [(f"oracle at {k}: stand still 3 s", k, "stand", [0, 0]), (f"oracle at {k}: snap reverse 1.0 s then stand", k, "snap_reverse", [1.0, 0]),
                      (f"oracle at {k}: snap reverse 0.5 s then stand", k, "snap_reverse", [0.5, 0]), (f"oracle at {k}: stand 1 s, then reverse 1.5 s (smoothed)", k, "stand_then_reverse", [1.5, 0])]
    seeds = list(range(11000, 11060))
    with get_context("spawn").Pool(6) as pool:
        for name, k, resp, th in conds:
            res = pool.map(run, [(s, k, resp, th) for s in seeds])
            fall = np.mean([r["fell"] for r in res])
            tf = [r["t_fall"] for r in res if r["fell"]]
            trig = [r for r in res if r["triggered"]]
            saved10 = np.mean([not (r["fell"] and r["t_fall"] - r["t_trig"] < 10.0) for r in trig]) if trig else float("nan")
            rd = [r for r in trig if r["resp_done"] or r["resp_fell"]]
            safe_resp = np.mean([(not r["resp_fell"]) and r["resp_done"] and r["resp_over_end"] == 0 for r in rd]) if rd else float("nan")
            fell_resp = np.mean([r["resp_fell"] for r in rd]) if rd else float("nan")
            print(f"LEDGE-RESP {name:70s} fell DURING the response {fell_resp:.2f} | safe at the end of the response (no fall, overhang cleared) {safe_resp:.2f}", flush=True)
            print(f"LEDGE {name:78s} fell {fall:.2f} | median time to fall {np.median(tf) if tf else float('nan'):5.1f} s | triggers {len(trig)}/{len(res)}, no fall within 10 s of the trigger {saved10:.2f}", flush=True)
    print("LEDGE_DONE", flush=True)


if __name__ == "__main__":
    main()
