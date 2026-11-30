"""Video: the step-climbing STRATEGY (approach, feel, place, pull) at its best (the last passed rung's parameters, data/selfmodel/step_strategy.json) on 1 / 2 / 3 cm steps, side-on camera, the first demonstration start of
each clip. Caption: phase, the sensed lift scale s* (the height estimate from the contact receding), the front-most touching module, outcome. docs/media/edge_sensing/steps/step_strategy.mp4
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_curriculum as S  # noqa: E402
import step_strategy as T  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/steps/step_strategy.mp4")


def main() -> None:
    rows = [r for r in json.loads(Path("data/selfmodel/step_strategy.json").read_text())["rows"] if r["passed"]]
    x = np.array(rows[-1]["params"])
    vw = VideoWriter(OUT, (1280, 720), 20)
    dy, mu = S.starts(100000, 16)[0]
    for h in (0.01, 0.02, 0.03):
        S.MODE["m"] = "up"
        sim, _ = S.sim_for(h)
        m = sim.model
        m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
        rend = mujoco.Renderer(m, height=720, width=1280)
        cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 2.0, -12.0, 90.0
        state = {"t_ok": None}

        def cb(sim_, i, phase, s_cur, s_star, kf, nt, done, _h=h, _rend=rend, _cam=cam):
            p = sim_.data.xipos[sim_.m0_id:sim_.m0_id + 11]
            _cam.lookat[:] = [float(p[:, 0].mean()), 0.0, 0.05]
            _rend.update_scene(sim_.data, camera=_cam)
            if done and state["t_ok"] is None:
                state["t_ok"] = i
            outcome = "ALL modules on top: SUCCESS" if state["t_ok"] is not None else "in progress"
            cap = (f"Step-climbing STRATEGY, step {_h * 100:.0f} cm | phase: {phase.upper()} | sensed lift scale {s_cur:.2f} | front-most touching module: {'none' if kf < 0 else kf} ({nt} touching) | {outcome} | t = {(i + 1) * S.DT:4.1f} s")
            vw.write(burn_caption_wrapped(np.array(_rend.render(), copy=True), cap))

        T.rollout(h, x, dy, mu, cb=cb)
        rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
