"""CONTROLS for the learned contour-following policy (owner, 2026-11-30: "the robot is blind except for touch ... in the video it is following the contour based on vision or something").
The metric is the angle swept around the ORIGIN (where the cylinder stands) in 60 s, on the same 36 fresh starts (2 sets of 18) as the evaluation. Conditions:
  policy            : the trained recurrent policy as evaluated
  blind policy      : the same policy with every contact input zeroed (mask, point, force) and the time-since-contact input frozen; heading change kept (IMU-like)
  policy, no cylinder: the same policy and starts with the cylinder moved 6 m away (no contact is ever possible): does it still 'circle' the origin?
  fixed forward / arc_left / arc_right : one gait for the whole run (no sensing at all)
For the conditions without a cylinder or without sensing the 'first contact' pre-walk of the evaluation is replaced by walking forward 3 s from the same aimed start.
    python scripts/selfmodel/contour_controls.py
"""

from __future__ import annotations

import json
import math
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contour_follow as CF  # noqa: E402
import contour_rnn2 as C  # noqa: E402
from obstacle_sim_r7 import ObstacleSceneR7  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402

DT = 0.05
_SC: dict = {}


def run(job):
    cond, r, seed, w = job
    key = (r, cond == "nocyl")
    if key not in _SC:
        _SC.clear()
        cx = 6.0 if cond == "nocyl" else 0.0
        _SC[key] = ObstacleSceneR7(0, obs=(("cyl", cx, 0.0, 0.0, r, r),), walls=())
        _SC[key].gaits = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
    sc = _SC[key]
    Wi, Wh, b, Wo, bo = C.unpack(np.asarray(w, float))
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    phi = float(rng.uniform(0, 2 * math.pi)); rr = r + 0.10
    hd = phi + math.pi + math.radians(40.0 + float(rng.uniform(-8, 8)))
    d.qpos[0], d.qpos[1] = rr * math.cos(phi) - 0.095 * math.cos(hd), rr * math.sin(phi) - 0.095 * math.sin(hd)
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())
    touched = False
    for _ in range(int(10.0 / DT)):
        sim.step(g.step_named("forward"), DT)
        if cond != "nocyl" and sc.contacts()[0] >= 1:
            touched = True
            break
        if cond == "nocyl" and _ >= int(3.0 / DT):
            touched = True
            break
    if not touched and cond not in ("fixed_forward", "fixed_arc_left", "fixed_arc_right", "blind"):
        return None
    ang0 = math.atan2(d.xipos[sim.m0_id][1], d.xipos[sim.m0_id][0])
    h, name, angs, cont, last_c = np.zeros(C.NH), "forward", [], [], 0
    fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; hd0 = math.atan2(fwd0[1], fwd0[0])
    for i in range(int(C.HORIZON / DT)):
        c = sc.contacts()
        if cond.startswith("fixed_"):
            name = cond[6:]
        elif i % C.HOLD == 0:
            o = np.zeros(C.NI)
            blind = cond == "blind"
            if not blind:
                o[:11] = c[1].astype(float)
                if c[0] > 0:
                    pt = np.asarray(c[2], float); o[11], o[12] = np.clip(pt[0] / 0.3, -1, 1), np.clip(pt[1] / 0.3, -1, 1)
                o[13] = 1.0 if c[0] > 0 else 0.0
                o[14:25] = np.clip(np.asarray(c[4], float) / 5.0, 0, 1)
            fwd = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]
            dh = math.atan2(fwd[1], fwd[0]) - hd0
            o[25], o[26] = math.sin(dh), math.cos(dh)
            o[27] = 1.0 if blind else min(i - last_c, 200) / 100.0
            if c[0] > 0:
                last_c = i
            h = np.tanh(Wi @ o + Wh @ h + b)
            name = C.ACTIONS[int(np.argmax(Wo @ h + bo))]
        sim.step(g.step_named(name), DT)
        hp = d.xipos[sim.m0_id]
        angs.append(math.atan2(hp[1], hp[0])); cont.append(c[0] > 0)
        if not np.isfinite(d.qpos).all():
            return None
    sw = np.unwrap(np.array([ang0] + angs))
    return {"swept": abs(math.degrees(float(sw[-1] - sw[0]))), "contact": float(np.mean(cont))}


def main() -> None:
    w = json.loads(Path("data/selfmodel/contour_rnn2_fixed.json").read_text())["best"]
    conds = ["policy", "blind", "nocyl", "fixed_forward", "fixed_arc_left", "fixed_arc_right"]
    with get_context("spawn").Pool(4) as pool:
        for cond in conds:
            jobs = [(cond, CF.RADII[i % 3], seed0 + 31 * i + 1, w) for seed0 in (900_000, 800_000) for i in range(18)]
            res = [x for x in pool.map(run, jobs) if x is not None]
            sw = np.array([x["swept"] for x in res])
            print(f"CTRL {cond:15s}: >= 270 deg in {np.mean(sw >= 270) * 100:3.0f}% of {len(sw)} episodes | mean swept {sw.mean():4.0f} deg | median {np.median(sw):4.0f} | contact fraction {np.mean([x['contact'] for x in res]):.2f}", flush=True)
    print("CTRL_DONE", flush=True)


if __name__ == "__main__":
    main()
