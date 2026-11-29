"""Video: truth (solid) vs the self-model's estimated body (translucent boxes, colour = per-module position error) on a HELD-OUT motion episode.

    python scripts/selfmodel/video_estimates.py data/selfmodel/runs/<date>_ssl1 [--tag stage-label]
2x2 panels: SSL probe | raw-history probe | joint-angle (kinematic) probe | mean body shape. Replays the logged commands through the sim (deterministic).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from petctl.rl.video import burn_caption
from petctl.selfmodel.env import FloatEnv
from petctl.selfmodel.features import K
from petctl.selfmodel.profiles import load_profile
from petctl.selfmodel.render import MEDIA_ROOT, SceneRenderer, VideoWriter

BAR = 96
PANELS = (("ssl_z", "SSL encoder + shape probe"), ("q_only", "joint angles -> pose (MLP)"),
          ("chain_q", "fitted joint chain (15 numbers/joint)"), ("mean_pose", "mean body shape (baseline)"))


def main() -> None:
    """Render the held-out episode."""
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--tag", default="")
    ap.add_argument("--fps", type=int, default=20)
    a = ap.parse_args()
    run = Path(a.run)
    man = json.loads((run / "manifest.json").read_text())
    v = np.load(run / "viz_heldout.npz")
    prof = load_profile(man["plant_profile"])
    env = FloatEnv(prof, 0)
    w, h = 640, 360
    rend = SceneRenderer(env.sim, (w, h), distance=0.75)
    out = MEDIA_ROOT / prof.name / run.name / f"estimates_heldout{('_' + a.tag) if a.tag else ''}.mp4"
    vw = VideoWriter(out, (2 * w, 2 * h + BAR), a.fps)
    env.reset()
    act, truth = v["act"], v["truth"]
    az = 130.0
    for t in range(act.shape[0] - 1):
        _, _, tr = env.step(act[t])
        if t < K - 1:
            continue
        i = t - (K - 1)
        az += 0.3
        panels = []
        for key, title in PANELS:
            est = v[f"est_{key}"][i]
            err = float(np.linalg.norm(est[:, :3] - truth[t, :, :3], axis=1).mean() * 100)
            panels.append(burn_caption(_panel(rend, est, tr, truth[t], az), f"{title}  mean err {err:4.1f} cm"))
        top, bot = np.concatenate(panels[:2], axis=1), np.concatenate(panels[2:], axis=1)
        frame = np.concatenate([top, bot], axis=0)
        cap = f"float_v1 | {man['name']} | HELD-OUT motion (pose-hold jumps, never trained on) | solid = truth, ghost = estimate, green<1cm red>=4cm | {a.tag}  t={i / a.fps * 1:4.1f}s"
        vw.write(_with_footer(frame, cap))
    vw.close()
    print(out)


def _panel(rend: SceneRenderer, est: np.ndarray, tr, true_pose: np.ndarray, az: float) -> np.ndarray:
    """Render the scene with the estimate ghost, no caption banner."""
    from petctl.selfmodel.render import draw_ghost

    rend.cam.azimuth = az
    rend.cam.lookat[:] = rend.sim.data.subtree_com[1]
    rend.rend.update_scene(rend.sim.data, camera=rend.cam, scene_option=rend.opt)
    draw_ghost(rend.rend.scene, est, tr.head_world, true_pose)
    return rend.rend.render()


def _with_footer(frame: np.ndarray, text: str) -> np.ndarray:
    from petctl.rl.video import burn_caption_wrapped
    bar = burn_caption_wrapped(np.zeros((BAR, frame.shape[1], 3), np.uint8), text)
    return np.concatenate([frame, bar], axis=0)


if __name__ == "__main__":
    main()
