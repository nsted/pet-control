"""Video: TOUCH-ONLY contour following (contour_rnn3: per-module contact flags, joint tracking errors, torques, previous action, time since contact; no compass). The best of 12 fresh starts by swept angle on cylinders of
radius 6 / 12 / 18 cm (45 s each), then the CONTROL on the 12 cm start: the same policy with every sensor input zeroed (blind). Caption: policy, radius, angle swept so far, gait, TRUE contact.
docs/media/edge_sensing/contour/contour_touch_only.mp4
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contour_rnn3 as C  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/contour/contour_touch_only.mp4")
RADII = (0.06, 0.12, 0.18)


def clip(vw, r, seed, w, blind, label):
    sc = C.scene(r, True)
    m = sc.sim.model
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    rend = mujoco.Renderer(m, height=720, width=1280)
    cam = mujoco.MjvCamera(); cam.lookat[:] = [0.0, 0.0, 0.03]; cam.distance, cam.elevation, cam.azimuth = (2.0 if r < 0.15 else 2.3), -62.0, 90.0
    n = {"i": 0}

    def cb(sc_, i, name, touching, swept):
        if i >= int(45.0 / C.DT):
            return
        rend.update_scene(sc_.sim.data, camera=cam)
        cap = (f"Touch-only contour following, cylinder radius {r * 100:.0f} cm | {label} | gait: {name} | touching (true contact): {'YES' if touching else 'no'} | swept around the cylinder: {swept:4.0f} deg ({swept / 360:.2f} laps) | t = {(i + 1) * C.DT:4.1f} s")
        vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))

    C.episode(r, seed, w, True, blind=blind, cb=cb)
    rend.close()


def main() -> None:
    w = json.loads(Path("data/selfmodel/contour_rnn3.json").read_text())["best"]
    vw = VideoWriter(OUT, (1280, 720), 20)
    best12 = None
    for r in RADII:
        cands = []
        for k in range(12):
            seed = 910000 + 31 * k
            x = C.episode(r, seed, w, True)
            if x is not None:
                cands.append((x[0], seed))
        sw, seed = max(cands)
        print(f"TOUCHVID best start r = {r}: seed {seed}, swept {sw:.0f} deg", flush=True)
        clip(vw, r, seed, w, False, "TOUCH-ONLY policy (best of 12 starts)")
        if r == 0.12:
            best12 = seed
    clip(vw, 0.12, best12, w, True, "CONTROL: the same policy with all sensor inputs zeroed")
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
