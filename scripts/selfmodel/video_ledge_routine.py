"""Video: the tuned ledge routine vs no response on the SAME start and wander commands. Overhead view of the 1.5 m platform; caption shows the condition, the routine's mode (WANDER / ESCAPE) and the
overhang count; the episode ends when the robot falls. Start picked where the unprotected robot falls early and the routine survives longer (stated in the caption).
docs/media/edge_sensing/ledge_routine/ledge_routine.mp4
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_routine as LR  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/ledge_routine/ledge_routine.mp4")


def main() -> None:
    net, mu, sd, thr, centres, esc, sc, Y, O = LR.build()
    best = json.loads(Path("data/selfmodel/ledge_routine_tune.json").read_text())["best"]
    LR.init_worker({k: v for k, v in net.state_dict().items()}, mu, sd, thr, centres, esc)
    pick = None
    for sd_ in range(60000, 60060):
        a, b = LR.run((sd_, "none", {})), LR.run((sd_, "detector", best))
        if a["fell"] and a["t_fall"] < 12 and ((not b["fell"]) or b["t_fall"] > 25):
            pick = (sd_, a, b)
            break
    print("picked", pick[0] if pick else None, flush=True)
    if pick is None:
        return
    sd_ = pick[0]
    W, H = 1280, 720
    sim = LR.ES._S["sim"]
    sim.model.vis.global_.offwidth, sim.model.vis.global_.offheight = W, H
    rend = mujoco.Renderer(sim.model, height=H, width=W)
    cam = mujoco.MjvCamera(); cam.distance, cam.azimuth, cam.elevation = 2.6, 90.0, -68.0
    cam.lookat[:] = [0.0, 0.0, 0.25]
    vw = VideoWriter(OUT, (W, H), 20)
    for cond, title in (("none", "NO RESPONSE (wander only)"), ("detector", "TUNED ROUTINE (detector -> escape gait)")):
        last = {"i": 0}

        def hook(sim_, mode, i, over, fell, _t=title):
            last["i"] = i
            rend.update_scene(sim_.data, camera=cam)
            cap = f"Ledge routine | {_t} | mode: {mode.upper()} | modules beyond the edge: {over} | t = {i * LR.DT:4.1f} s | same start and wander commands; picked: unprotected falls early, routine survives longer"
            vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
        LR._CB = hook
        r = LR.run((sd_, cond, best if cond == "detector" else {}))
        LR._CB = None
        for _ in range(40):
            rend.update_scene(sim.data, camera=cam)
            msg = f"RESULT: FELL at {r['t_fall']:.1f} s" if r["fell"] else f"RESULT: still on the platform after {r['seconds']:.0f} s"
            vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), f"Ledge routine | {title} | {msg}"))
    rend.close(); vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
