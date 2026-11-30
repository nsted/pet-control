"""Contact LOCATION from proprioception: when the body touches an obstacle, can the detector say WHICH module and from WHICH DIRECTION? Unseen arenas (train layouts 0-31, test 32-39).

Inputs: the same proprioceptive window features as the stage-1 detector (scripts/rl/edge_detector.py). Targets (privileged, scoring and training labels only):
  modules  : multi-label 'module k touches an obstacle' (11 outputs); region of the heaviest-loaded module (front 0-3 / middle 4-7 / rear 8-10)
  direction: horizontal bearing of the force-weighted direction TOWARD the obstacle, relative to the head's heading (left positive); 4 sectors: front |b|<45, left, right, back |b|>135
Reported on contact ticks of the test arenas vs chance.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
import edge_detector as ed  # noqa: E402
from edge_residual_probe import auc  # noqa: E402

import os  # noqa: E402
DATA = Path(os.environ.get("OBS_DATA", "data/selfmodel/obstacle_wander2.npz"))
CACHE = DATA.with_name(DATA.stem + "_feats.npz")
N = 11


def targets(z):
    mask, U, FN, R = z["mask"], z["mod_u"], z["mod_fn"], z["head_R"].reshape(-1, 3, 3)
    v = (U * FN[..., None]).sum(1)                                              # force-weighted direction toward the obstacle (world)
    h = R[:, :, 0]
    ang = np.arctan2(h[:, 0] * v[:, 1] - h[:, 1] * v[:, 0], h[:, 0] * v[:, 0] + h[:, 1] * v[:, 1])
    horiz = np.linalg.norm(v[:, :2], axis=1) > 0.2 * (np.linalg.norm(v, axis=1) + 1e-9)
    sector = np.where(np.abs(ang) < np.pi / 4, 0, np.where(ang >= np.pi / 4, 1, 2))
    sector = np.where(np.abs(ang) > 3 * np.pi / 4, 3, sector)                    # 0 front, 1 left, 2 right, 3 back
    heavy = np.argmax(FN, axis=1)
    return mask, ang, sector, horiz, heavy


def fit(Xtr, Ytr, out, loss, epochs=40, hidden=128, seed=0, w=None):
    torch.manual_seed(seed)
    net = torch.nn.Sequential(torch.nn.Linear(Xtr.shape[1], hidden), torch.nn.ReLU(), torch.nn.Linear(hidden, hidden), torch.nn.ReLU(), torch.nn.Linear(hidden, out))
    opt = torch.optim.Adam(net.parameters(), 2e-3)
    x = torch.tensor(Xtr, dtype=torch.float32); y = torch.tensor(Ytr, dtype=torch.float32 if loss == "bce" else torch.long)
    for _ in range(epochs):
        perm = torch.randperm(len(x))
        for i in range(0, len(x), 512):
            b = perm[i:i + 512]
            o = net(x[b])
            l = torch.nn.functional.binary_cross_entropy_with_logits(o, y[b], pos_weight=w) if loss == "bce" else torch.nn.functional.cross_entropy(o, y[b])
            opt.zero_grad(); l.backward(); opt.step()
    return net


def main() -> None:
    z = np.load(DATA)
    lens, lay = z["lens"], z["layout"]
    starts = np.concatenate([[0], np.cumsum(lens)])
    if CACHE.exists():
        F = np.load(CACHE)["F"]
    else:
        F = np.concatenate([ed.features(z["tau"][starts[i]:starts[i + 1]], z["err"][starts[i]:starts[i + 1]], z["qd"][starts[i]:starts[i + 1]], z["up"][starts[i]:starts[i + 1]],
                                        z["gyro"][starts[i]:starts[i + 1]], z["phase"][starts[i]:starts[i + 1]], z["params"][starts[i]:starts[i + 1]]) for i in range(len(lens))]).astype(np.float32)
        np.savez_compressed(CACHE, F=F)
    print("features", F.shape, flush=True)
    tick_lay = np.repeat(lay, lens)
    tr, te = tick_lay < 32, tick_lay >= 32
    mask, ang, sector, horiz, heavy = targets(z)
    nc = z["n_contact"]
    mu, sd = F[tr].mean(0), F[tr].std(0) + 1e-6
    Fn = (F - mu) / sd
    # ---- which modules
    pos_w = torch.tensor(np.clip((1 - mask[tr].mean(0)) / np.maximum(mask[tr].mean(0), 1e-3), 1, 30), dtype=torch.float32)
    net = fit(Fn[tr], mask[tr], N, "bce", w=pos_w)
    with torch.no_grad():
        P = torch.sigmoid(net(torch.tensor(Fn[te], dtype=torch.float32))).numpy()
    m_te, nc_te, heavy_te = mask[te], nc[te], heavy[te]
    print("\n=== WHICH MODULE touches (test arenas)")
    print("  per-module AUC (module 0 = head .. 10 = tail): " + " ".join(f"{auc(P[:, k], m_te[:, k]):.2f}" for k in range(N)))
    c = nc_te > 0
    top = P[c].argmax(1)
    hit = m_te[c][np.arange(c.sum()), top]
    near = np.array([m_te[c][i, max(0, t - 1):t + 2].any() for i, t in enumerate(top)])
    reg = lambda k: np.where(k <= 3, 0, np.where(k <= 7, 1, 2))
    print(f"  contact ticks: {c.sum()} | top-1 predicted module is touching: {hit.mean():.2f} | within +-1 module of a touching one: {near.mean():.2f} | chance (random module): {m_te[c].mean():.2f}")
    print(f"  region of the heaviest-loaded module (front/middle/rear) from the top predicted module: {np.mean(reg(top) == reg(heavy_te[c])):.2f} | majority-class baseline: {max(np.mean(reg(heavy_te[c]) == r) for r in range(3)):.2f}")
    # ---- direction at contact ticks
    ctr, cte = tr & (nc > 0) & horiz, te & (nc > 0) & horiz
    Xc = np.concatenate([Fn, mask.astype(np.float32)], axis=1) if False else Fn
    dnet = fit(Xc[ctr], sector[ctr], 4, "ce", epochs=60)
    with torch.no_grad():
        pr = dnet(torch.tensor(Xc[cte], dtype=torch.float32)).argmax(1).numpy()
    ytrue = sector[cte]
    names = ["front", "left", "right", "back"]
    print(f"\n=== DIRECTION of the obstacle relative to the head heading (4 sectors), {cte.sum()} contact ticks on unseen arenas")
    print(f"  accuracy {np.mean(pr == ytrue):.2f} | majority baseline {max(np.mean(ytrue == k) for k in range(4)):.2f} | class shares " + ", ".join(f"{n} {np.mean(ytrue == k):.2f}" for k, n in enumerate(names)))
    side = (ytrue == 1) | (ytrue == 2)
    print(f"  left vs right (only where the truth is left or right): {np.mean((pr == ytrue)[side]):.2f} correct of {side.sum()} (chance 0.50 if only those two were allowed; the model may also answer front/back)")
    conf = np.zeros((4, 4), int)
    for a, b in zip(ytrue, pr):
        conf[a, b] += 1
    print("  confusion (rows = truth, columns = predicted: front left right back):\n" + "\n".join(f"    {names[i]:5s} {conf[i]}" for i in range(4)))
    head_touch = mask[cte][:, :4].any(1)
    print(f"  accuracy when a front-third module touches: {np.mean((pr == ytrue)[head_touch]):.2f} ({head_touch.sum()} ticks) | when only middle/rear modules touch: {np.mean((pr == ytrue)[~head_touch]):.2f} ({(~head_touch).sum()} ticks)")


if __name__ == "__main__":
    main()
