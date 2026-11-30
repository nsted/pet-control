"""Video: the step-climbing curriculum gaits (data/selfmodel/step_curriculum_{up,down}.json), side-on camera. UP: the gait learned for 3 cm and 5 cm, then the gait at the ladder's limit trying 6 cm (fails).
DOWN: the gaits learned for 3 cm, 8 cm and 15 cm. Each clip = the first of the 16 fixed demonstration starts (heading offsets U(-0.2, 0.2), friction x U(0.9, 1.3)) for the clip's success rate; the caption states the stage's
success rate on fresh starts and this run's outcome. docs/media/edge_sensing/steps/step_climbing.mp4
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_curriculum as S  # noqa: E402

from petctl.rl.cpg import CPG  # noqa: E402
from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/steps/step_climbing.mp4")
DT, SECONDS, NJ = S.DT, S.SECONDS, S.NJ


def clip(vw, rend_cache, mode, h, params, rate_txt, dyaw, mu, W=1280, H=720):
    S.MODE["m"] = mode
    sim, z_rest = S.sim_for(h)
    m, d = sim.model, sim.data
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    rend = mujoco.Renderer(m, height=H, width=W)
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation, cam.azimuth = 2.0, -12.0, 90.0                 # camera on the -y side looking +y: travel is left to right
    floor = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_type[g] == 0]
    mu0 = m.geom_friction[floor, 0].copy(); m.geom_friction[floor, 0] = mu0 * mu
    down = mode == "down"
    try:
        sim.reset()
        yaw = float(params[-1]) + dyaw
        d.qpos[0], d.qpos[1] = (0.05 if down else -0.05), 0.0
        d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        if down:
            d.qpos[2] += h + 0.004
        sim.step(np.zeros(NJ), 0.8)
        cpg = CPG(NJ, smooth_hz=0.0); cpg.reset(np.array(params[:-1]), 0.0)
        prev = sim.joint_pos().copy()
        vz_min, p_prev, t_ok = 0.0, d.xipos[sim.m0_id:sim.m0_id + 11, 2].copy(), None
        for i in range(int(SECONDS / DT)):
            prev = prev + np.clip(cpg.step(DT, np.array(params[:-1])) - prev, -7.0 * DT, 7.0 * DT)
            sim.step(prev, DT)
            p = d.xipos[sim.m0_id:sim.m0_id + 11]
            vz_min = min(vz_min, float(((p[:, 2] - p_prev) / DT).min())); p_prev = p[:, 2].copy()
            if down:
                done = bool(((p[:, 0] > 0.37) | (p[:, 0] < -0.67) | (np.abs(p[:, 1]) > 0.62)).all() and (p[:, 2] < z_rest + h + 0.04).all())
            else:
                done = bool(((p[:, 2] > z_rest + 0.7 * h) & (p[:, 0] > 0.36) & (p[:, 0] < 1.34) & (np.abs(p[:, 1]) < 0.6)).all())
            if done and t_ok is None:
                t_ok = i * DT
            cam.lookat[:] = [float(p[:, 0].mean()), 0.0, 0.05]
            rend.update_scene(d, camera=cam)
            if t_ok is None:
                state = "in progress"
            elif down:
                state = f"DOWN, peak downward speed {-vz_min:.2f} m/s ({'GENTLE' if vz_min > -S.V_MAX else 'hard drop'})"
            else:
                state = "ALL modules on top: SUCCESS"
            cap = (f"Step {'DESCENT' if down else 'CLIMB'}, height {h * 100:.0f} cm | learned open-loop gait | {rate_txt} | this run: {state} | t = {(i + 1) * DT:4.1f} s")
            vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
            if t_ok is not None and i * DT > t_ok + 1.5:
                break
    finally:
        m.geom_friction[floor, 0] = mu0
        rend.close()


def main() -> None:
    up = {round(r["h"], 3): r for r in json.loads(Path("data/selfmodel/step_curriculum_up.json").read_text())["rows"]}
    dn = {round(r["h"], 3): r for r in json.loads(Path("data/selfmodel/step_curriculum_down.json").read_text())["rows"]}
    vw = VideoWriter(OUT, (1280, 720), 20)
    st = S.starts(100000, 16)
    plan = [("up", 0.03, up), ("up", 0.05, up), ("up", 0.06, up), ("down", 0.03, dn), ("down", 0.08, dn), ("down", 0.15, dn)]
    for mode, h, rows in plan:
        r = rows.get(round(h, 3))
        if r is None:
            continue
        dy, mu = st[0]
        clip(vw, None, mode, h, r["params"], f"stage success on fresh starts: {r['success'] * 100:.0f}% ({'passed' if r['passed'] else 'LIMIT: not solved'})", dy, mu)
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
