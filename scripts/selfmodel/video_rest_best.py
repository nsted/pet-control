"""Video: the searched REST POSTURE vs the straight body at the ledge. For each resting roll (0, 120, 240 deg) the straight body and the searched posture are shown with 0 (supported) and 2 modules beyond
the edge; live readout of the loudest joint torque.   docs/media/edge_sensing/rest_test/rest_best_posture.mp4   (needs data/selfmodel/rest_search.json)
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import edge_rest_test as E  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/rest_test/rest_best_posture.mp4")


def place(s, q_hold: np.ndarray, k: int, roll_deg: float, yaw: float = 0.0) -> None:
    d = s.data
    s.reset(q_hold)
    r = math.radians(roll_deg)
    qyaw, qroll, qh = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]), np.array([math.cos(r / 2), math.sin(r / 2), 0, 0]), np.zeros(4)
    mujoco.mju_mulQuat(qh, qyaw, qroll)
    d.qpos[3:7] = qh
    d.qpos[0:3] = [0.0, 0.0, s.z0 + E.H + 0.03]
    mujoco.mj_forward(s.model, d)
    xs = np.sort(E.positions(s)[:, 0])[::-1]
    d.qpos[0] = (E.HALF - 0.07 - xs[0]) if k == 0 else (E.HALF + 0.004 - xs[k - 1])       # supported: head 7 cm inside the edge (in view); k modules: their centres just beyond it
    mujoco.mj_forward(s.model, d)


def main() -> None:
    res = json.loads(Path("data/selfmodel/rest_search.json").read_text())
    best = np.array(res["best_q"])
    s = E.sim()
    m, d = s.model, s.data
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    rend = mujoco.Renderer(m, height=H, width=W)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [E.HALF - 0.12, 0.0, E.H]
    cam.distance, cam.azimuth, cam.elevation = 0.95, 90.0, -14.0
    vw = VideoWriter(OUT, (W, H), 20)
    clips = [("STRAIGHT body", np.zeros(E.NJ)), ("SEARCHED rest posture", best)]
    for roll in (0, 120, 240):
        for name, q in clips:
            for k in (0, 2):
                place(s, q, k, roll)
                for t in range(50):
                    s.step(q, 0.05)
                    loud = float(np.abs(s.joint_torque()).max())
                    rend.update_scene(d, camera=cam)
                    cap = (f"Rest posture at the ledge | {name} | resting roll {roll} deg | {'supported (nothing over the edge)' if k == 0 else '2 modules beyond the edge'} | loudest joint torque {loud:.2f} N.m | "
                           f"search score {res['fresh_rescore']['score']:.2f} (fresh), straight {res['baseline_straight']['score']:.2f} | t = {t * 0.05:.1f} s")
                    vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
    rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
