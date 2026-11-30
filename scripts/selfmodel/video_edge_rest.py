"""Video: the twist-chain rest singularity. A straight body with k modules beyond a 25 cm ledge, joints held at zero. Rolled 0 deg the joint axes lie in the vertical plane and the motors feel nothing;
rolled 120 deg they carry the cantilever. Live readout of the loudest joint's torque and tracking error.   docs/media/edge_sensing/rest_test/
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import edge_rest_test as E  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/rest_test/rest_singularity.mp4")
CLIPS = [(3, 0, "ROLL 0: every joint axis lies in the vertical plane through the chain"), (3, 120, "ROLL 120: joint axes tilted off the vertical plane"),
         (1, 120, "ROLL 120, 1 module beyond the edge"), (2, 120, "ROLL 120, 2 modules beyond the edge")]


def place(s, k: int, roll_deg: float) -> None:
    d = s.data
    s.reset(np.zeros(E.NJ))
    r = math.radians(roll_deg)
    d.qpos[3:7] = [math.cos(r / 2), math.sin(r / 2), 0, 0]
    d.qpos[0:3] = [0.0, 0.0, s.z0 + E.H + 0.03]
    mujoco.mj_forward(s.model, d)
    xs = np.sort(E.positions(s)[:, 0])[::-1]
    d.qpos[0] = E.HALF + 0.004 - xs[k - 1]
    mujoco.mj_forward(s.model, d)


def main() -> None:
    s = E.sim()
    m, d = s.model, s.data
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    rend = mujoco.Renderer(m, height=H, width=W)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [E.HALF - 0.12, 0.0, E.H]
    cam.distance, cam.azimuth, cam.elevation = 0.95, 90.0, -14.0
    vw = VideoWriter(OUT, (W, H), 20)
    for k, roll, title in CLIPS:
        place(s, k, roll)
        for t in range(70):
            s.step(np.zeros(E.NJ), 0.05)
            tau, err = np.abs(s.joint_torque()).max(), np.abs(0 - s.joint_pos()).max()
            sag = (E.positions(s)[:k, 2].min() - E.H) * 100
            rend.update_scene(d, camera=cam)
            cap = (f"Held straight body, {k} module{'s' if k > 1 else ''} beyond the ledge | {title} | loudest joint torque {tau:.2f} N.m (cap 0.50), tracking error {err:.2f} rad | "
                   f"lowest overhanging module {sag:+.1f} cm vs the platform | t = {t * 0.05:.1f} s")
            vw.write(burn_caption_wrapped(rend.render(), cap))
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
