"""Video: the floating robot babbling (what the self-model's data looks like). docs/media/self_model/<profile>/<run>/babble.mp4"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

from petctl.selfmodel.babble import Babbler
from petctl.selfmodel.env import FloatEnv
from petctl.selfmodel.profiles import load_profile
from petctl.selfmodel.render import MEDIA_ROOT, SceneRenderer, VideoWriter


def main() -> None:
    """Render 3 babbling segments with a caption that says what is shown."""
    run_name = sys.argv[1] if len(sys.argv) > 1 else "babble1"
    prof = load_profile("float_v1")
    env = FloatEnv(prof, 1)
    rend = SceneRenderer(env.sim)
    out = MEDIA_ROOT / prof.name / run_name / "babble.mp4"
    vw = VideoWriter(out, rend.size, int(prof.control_hz))
    rng = np.random.default_rng(7)
    seg_s, az = 12, 130.0
    for mode in ("sine", "walk", "holds"):
        b = Babbler(mode, env.nj, rng, prof.control_hz)
        env.reset()
        for k in range(int(seg_s * prof.control_hz)):
            env.step(b.target(k))
            n_c = int(env._truth().contact.sum())
            az += 0.25
            cap = (f"SSL layer 1 data: random actuator babbling, mode={mode} | float_v1 (no gravity, no floor, self-collision on) | 11 modules, torque cap 0.5 N.m | "
                   f"t={k / prof.control_hz:4.1f}s modules in self-contact: {n_c}")
            vw.write(rend.frame(cap, azimuth=az))
    vw.close()
    print(out)


if __name__ == "__main__":
    main()
