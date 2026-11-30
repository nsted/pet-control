"""Video: the body model learning itself with NO pose labels. A held-out episode is replayed while the label-free fit advances through its training snapshots;
the ghost (translucent boxes, colour = error vs truth) converges onto the true body. Truth is used only to colour and to align the arbitrary head-frame gauge.

    python scripts/selfmodel/video_identification.py data/selfmodel/runs/<date>_ident1 [--tag text]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch

from petctl.selfmodel.env import FloatEnv
from petctl.selfmodel.ident import FloatingChain, similarity_align
from petctl.selfmodel.logger import load_shards
from petctl.selfmodel.profiles import load_profile
from petctl.selfmodel.render import MEDIA_ROOT, SceneRenderer, VideoWriter
from petctl.selfmodel.runs import RUNS_DIR
from petctl.selfmodel.splits import split_episodes


def main() -> None:
    """Render the learning-progress video."""
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--tag", default="")
    ap.add_argument("--fps", type=int, default=20)
    a = ap.parse_args()
    run = Path(a.run)
    man = json.loads((run / "manifest.json").read_text())
    res = json.loads((run / "results.json").read_text())
    snaps = np.load(run / "snapshots.npz")
    n, every = int(snaps["n"]), int(snaps["snap_every"])
    data_run = RUNS_DIR / man["depends_on"][0]
    d = load_shards(data_run)
    sp = split_episodes(d["mode"], man["seed"])
    ho = sp["heldout"][0]
    val = d["obs"][sp["val"]][:, 3:].reshape(-1, 36)[::7]
    val_truth = d["pose"][sp["val"]][:, 3:].reshape(-1, 11, 9)[::7]
    prof = load_profile(man["plant_profile"])
    env = FloatEnv(prof, 0)
    rend = SceneRenderer(env.sim, (1280, 720), distance=0.7)
    out = MEDIA_ROOT / prof.name / run.name / f"learning_own_body{('_' + a.tag) if a.tag else ''}.mp4"
    vw = VideoWriter(out, rend.size, a.fps)
    qv = torch.from_numpy(val[:, :10])
    models = []
    for i in range(n):
        m = FloatingChain(0)
        m.load_state_dict({k: torch.from_numpy(snaps[f"s{i}_{k}"]) for k in m.state_dict()})
        with torch.no_grad():
            _, G, s = similarity_align(m.chain.kinematics(qv)["p"], torch.from_numpy(val_truth[..., :3]))
        models.append((m, G, s))
    act, truth = d["act"][ho], d["pose"][ho]
    hist = {h[0]: h[1] for h in res["restarts"][res["selected_restart"]]["history"]}
    env.reset()
    T = act.shape[0] - 1
    az = 130.0
    for t in range(T):
        _, _, tr = env.step(act[t])
        si = min(n - 1, int(t / T * n))
        m, G, s = models[si]
        with torch.no_grad():
            k = m.chain.kinematics(torch.from_numpy(tr.q[None]))
            p = (s * (k["p"][0] @ G.T)).numpy()
            R = (G @ k["R"][0]).numpy()
        est = np.concatenate([p, R[:, :, 0], R[:, :, 1]], axis=1).astype(np.float32)
        err = float(np.linalg.norm(p - truth[t][:, :3], axis=1).mean() * 100)
        nm = hist.get(si * every, float("nan"))
        az += 0.3
        cap = (f"float_v2 | label-free body identification (no pose labels): fit = tail-gyro prediction under zero angular momentum | training step {si * every:5d} | "
               f"gyro error {nm * 100:5.1f}% of signal | body-model error vs truth {err:5.1f} cm (after fixing the arbitrary head-frame gauge) | HELD-OUT motion | {a.tag}")
        frame = rend.frame(cap, ghost=(est, tr.head_world, truth[t]), azimuth=az)
        vw.write(frame)
    for _ in range(2 * a.fps):
        vw.write(frame)
    vw.close()
    print(out)


if __name__ == "__main__":
    main()
