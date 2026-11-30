"""Video: the in-gait obstacle detector on a held-out arena episode. Overhead view; the robot wanders with library gaits; a red band shows when the detector fires (held for 1 s, the pause
a confirm-by-exploring stage would use); the caption shows the TRUE contact state (privileged, for the viewer only). Operating point: about 0.1 false alarms per second.   docs/media/edge_sensing/obstacle/
"""

from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
import edge_detector as ed  # noqa: E402
from edge_residual_probe import mlp_fit, pred  # noqa: E402
from edge_suspect_curve import edges, fire_signal  # noqa: E402
from obstacle_sim import DATA_DEFAULT, HALF, ObstacleScene  # noqa: E402
from obstacle_suspect_curve import encounters, safe_mask  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/obstacle/obstacle_suspect.mp4")
FONT = ImageFont.load_default(size=28)
DT = 0.05


def feats(z, sl):
    return ed.features(z["tau"][sl], z["err"][sl], z["qd"][sl], z["up"][sl], z["gyro"][sl], z["phase"][sl], z["params"][sl])


def main() -> None:
    z = np.load(DATA_DEFAULT)
    lens, lay = z["lens"], z["layout"]
    starts = np.concatenate([[0], np.cumsum(lens)])
    sls = [slice(starts[i], starts[i + 1]) for i in range(len(lens))]
    nc = z["n_contact"]
    tr_ep = [i for i in range(len(lens)) if lay[i] < 32][::2]                   # half of the training episodes: enough for a video detector
    te_ep = [i for i in range(len(lens)) if lay[i] >= 32]
    pick = max(te_ep, key=lambda i: len(encounters(nc[sls[i]])))
    print(f"train {len(tr_ep)} eps; video episode {pick} (layout {lay[pick]}, {len(encounters(nc[sls[pick]]))} encounters)", flush=True)
    X = [feats(z, sls[i]) for i in tr_ep]
    Y = [(nc[sls[i]] > 0).astype(np.float32) for i in tr_ep]
    Xtr, ytr = np.concatenate(X), np.concatenate(Y)
    mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-6
    net = mlp_fit((Xtr - mu) / sd, ytr, pos_w=torch.tensor((1 - ytr.mean()) / max(ytr.mean(), 1e-3)), seed=0, hidden=64)

    def score(sl):
        return 1 / (1 + np.exp(-pred(net, (feats(z, sl) - mu) / sd)[:, 0]))
    cal = te_ep[:24]
    cal_sc = {i: score(sls[i]) for i in cal}
    safe = np.concatenate([cal_sc[i][safe_mask(nc[sls[i]])] for i in cal])
    thr = float(np.quantile(safe, 0.99))
    for q in np.linspace(0.90, 0.9999, 60):                                         # threshold for about 0.1 false alarms per second on the calibration episodes
        t_ = float(np.quantile(safe, q))
        fa = sum(int(safe_mask(nc[sls[i]])[edges(fire_signal(cal_sc[i], t_, 1))].sum()) for i in cal) / (sum(safe_mask(nc[sls[i]]).sum() for i in cal) * DT)
        if fa <= 0.1:
            thr = t_
            break
    sc = score(sls[pick])
    fire = fire_signal(sc, thr, 1)
    ev = edges(fire)
    n = nc[sls[pick]]
    print(f"threshold {thr:.3f}; fires {len(ev)}; encounters {len(encounters(n))}", flush=True)
    hold = np.zeros(len(n), bool)
    for e_ in ev:
        hold[e_:e_ + 20] = True
    layout_seed = int(lay[pick])
    seed = 1000 * layout_seed + (pick % 12)
    scene = ObstacleScene(layout_seed)
    m = scene.sim.model
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    rend = mujoco.Renderer(m, height=H, width=W)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0, 0]
    cam.distance, cam.azimuth, cam.elevation = 1.7, 90.0, -62.0
    opt = mujoco.MjvOption()
    opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
    vw = VideoWriter(OUT, (W, H), 20)
    state = {"fires": 0}

    def cb(sc_, i):
        if i >= len(n):
            return
        if i in set(ev):
            state["fires"] += 1
        cam.lookat[:] = sc_.sim.data.subtree_com[1] + np.array([0.0, 0.0, 0.0])                # follow the robot
        rend.update_scene(sc_.sim.data, camera=cam, scene_option=opt)
        touching = n[i] > 0
        cap = (f"Obstacle arena | library gait, random wander | in-gait detector (about 0.1 false alarms/s, trained on other arenas) | TRUE contact: "
               f"{'TOUCHING an obstacle (' + str(int(n[i])) + ' module' + ('s' if n[i] > 1 else '') + ')' if touching else 'free'} | detector fires so far: {state['fires']} | t = {i * DT:4.1f} s")
        fr = burn_caption_wrapped(rend.render(), cap)
        img = Image.fromarray(fr)
        dr = ImageDraw.Draw(img, "RGBA")
        col = (220, 40, 40, 230) if hold[i] else (40, 150, 60, 200)
        dr.rectangle([0, H - 56, W, H], fill=col)
        dr.text((16, H - 46), "DETECTOR: SUSPECT - a confirm-by-exploring stage would pause and probe here" if hold[i] else "DETECTOR: no suspicion", fill=(255, 255, 255, 255), font=FONT)
        vw.write(np.asarray(img))

    scene.run(seed, seconds=len(n) * DT, frame_cb=cb)
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
