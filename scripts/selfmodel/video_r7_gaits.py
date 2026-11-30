"""Video: the six gaits found under the 7 rad/s target-rate limit (scripts/rl/gait_search_cma.py with PETCTL_RATE_LIMIT=7), each 6 s on flat ground from standing; caption = gait, measured speed, search score.
docs/media/edge_sensing/gaits/r7_gait_library.mp4
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from r7_gaits import OBJECTIVES, R7Gaits  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402
from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402

DT = 0.05
OUT = Path("docs/media/edge_sensing/gaits/r7_gait_library.mp4")
TITLES = {"arc_left": "CURVE LEFT (forward while turning)", "arc_right": "CURVE RIGHT (forward while turning)", "forward": "FORWARD", "reverse": "REVERSE", "left": "SIDESTEP LEFT", "right": "SIDESTEP RIGHT", "turn_left": "TURN LEFT", "turn_right": "TURN RIGHT"}


def main() -> None:
    g = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
    sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004))
    m, d = sim.model, sim.data
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    rend = mujoco.Renderer(m, height=H, width=W)
    cam = mujoco.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 1.5, 130.0, -38.0
    vw = VideoWriter(OUT, (W, H), 20)
    for name in OBJECTIVES:
        sim.reset(); sim.step(np.zeros(10), 0.8)
        g.reset(sim.joint_pos())
        p0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
        fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
        yaw0 = math.atan2(fwd0[1], fwd0[0])
        t0_hist = []
        for i in range(160):
            sim.step(g.step_named(name), DT)
            com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
            fw = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]
            yaw = math.atan2(fw[1], fw[0])
            t = (i + 1) * DT
            if i == 59:
                p3, yaw3 = com.copy(), yaw                                    # the search measures after a 3 s warm-up; so does this caption
            if i >= 60:
                tt = (i - 59) * DT
                disp = (com - p3)[:2]
                vx, vy = float(disp @ fwd0) / tt, float(disp @ np.array([-fwd0[1], fwd0[0]])) / tt
                dyaw = math.atan2(math.sin(yaw - yaw3), math.cos(yaw - yaw3)) / tt
                meas = f"measured since the 3 s warm-up: vx {100 * vx:+.0f}, vy {100 * vy:+.0f} cm/s, yaw {dyaw:+.2f} rad/s (single head-tail chord)"
            else:
                meas = "warming up (the search measures after 3 s)"
            cam.lookat[:] = com
            rend.update_scene(d, camera=cam)
            tab = g.table.get(name)
            cap = (f"Gaits found under the 7 rad/s joint-target limit (deployable) | {TITLES[name]} | search: vx {100 * tab['v'][0]:+.0f}, vy {100 * tab['v'][1]:+.0f} cm/s, yaw {tab['v'][2]:+.2f} rad/s | "
                   f"{meas} | t = {t:3.1f} s")
            vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
    rend.close(); vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
