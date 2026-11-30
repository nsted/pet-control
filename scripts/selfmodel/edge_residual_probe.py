"""Does 'expected proprioception given the gait' expose edge overhang? Uses the existing edge rollouts (data/rl/edge/wander_data2.npz, docs/plans/EDGE_AVOIDANCE.md).

An expected-load model predicts joint torque and tracking error from what the robot itself commands (gait phase, gait parameters) and the gravity direction (IMU), trained ONLY on ticks that are
clearly supported (no overhang, > 15 cm from the edge). The residual (measured - expected) is then the signal. Compared on the same held-out episodes with the existing supervised detector:
  A  existing detector features (supervised MLP)        B  A + residual features (supervised MLP)        C  residual alone, one-class (no overhang labels used at all)
Metrics: AUC for 'overhanging now' (look 0) and 'overhang within 0.5 s' (look 10); lead time before 3 modules overhang at <= 2 % false alarms on negative ticks.

    python scripts/selfmodel/edge_residual_probe.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
import edge_detector as ed  # noqa: E402

import os  # noqa: E402
DATA = Path(os.environ.get("EDGE_DATA", "data/rl/edge/wander_data2.npz"))
torch.set_num_threads(4)


def auc(s: np.ndarray, pos: np.ndarray) -> float:
    r = np.empty(len(s)); r[np.argsort(s)] = np.arange(len(s))
    return float((r[pos].sum() - pos.sum() * (pos.sum() - 1) / 2) / (pos.sum() * (~pos).sum()))


def mlp_fit(X, Y, epochs=40, pos_w=None, seed=0, out=1, loss="bce", hidden=128):
    torch.manual_seed(seed)
    net = torch.nn.Sequential(torch.nn.Linear(X.shape[1], hidden), torch.nn.ReLU(), torch.nn.Linear(hidden, hidden), torch.nn.ReLU(), torch.nn.Linear(hidden, out))
    opt = torch.optim.Adam(net.parameters(), 2e-3)
    x, y = torch.tensor(X, dtype=torch.float32), torch.tensor(Y, dtype=torch.float32)
    for _ in range(epochs):
        perm = torch.randperm(len(x))
        for i in range(0, len(x), 512):
            b = perm[i:i + 512]
            o = net(x[b])
            l = torch.nn.functional.binary_cross_entropy_with_logits(o.squeeze(1), y[b], pos_weight=pos_w) if loss == "bce" else torch.nn.functional.mse_loss(o, y[b])
            opt.zero_grad(); l.backward(); opt.step()
    return net


def pred(net, X):
    with torch.no_grad():
        return net(torch.tensor(X, dtype=torch.float32)).numpy()


def ema(a: np.ndarray, alpha: float) -> np.ndarray:
    out = np.zeros_like(a); acc = a[0]
    for i in range(len(a)):
        acc = alpha * a[i] + (1 - alpha) * acc
        out[i] = acc
    return out


def lead_times(scores: list[np.ndarray], O: list[np.ndarray], thr: float) -> tuple[int, int, float, float]:
    """(#episodes with overhang, #detected before 3 modules overhang, median warning before 3-module overhang (s), median fire time relative to the first overhang tick (s))."""
    warn, rel, n, ok = [], [], 0, 0
    for s, oh in zip(scores, O):
        i1, i3 = np.where(oh >= 1)[0], np.where(oh >= 3)[0]
        if len(i1) == 0:
            continue
        n += 1
        fire = np.where(s > thr)[0]
        pre = fire[fire <= (i3[0] if len(i3) else len(oh) - 1)]
        if len(pre):
            ok += 1
            warn.append(((i3[0] if len(i3) else len(oh) - 1) - pre[0]) * 0.05); rel.append((pre[0] - i1[0]) * 0.05)
    return n, ok, float(np.median(warn)) if warn else float("nan"), float(np.median(rel)) if rel else float("nan")


def main() -> None:
    z = np.load(DATA)
    lens = z["lens"]; ntr = int(0.8 * len(lens))
    starts = np.concatenate([[0], np.cumsum(lens)])
    sl = [slice(starts[i], starts[i + 1]) for i in range(len(lens))]
    tau, err, up, phase, params, dist, over = (z[k] for k in ("tau", "err", "up", "phase", "params", "dist_edge", "overhang"))
    print(f"episodes {len(lens)} (train {ntr}), phase dims {phase.shape[1]}, params dims {params.shape[1]}, tau std {tau.std():.3f} N.m, overhang ticks {np.mean(over > 0):.3f}")
    # ---- expected-load model on supported ticks of the training episodes
    tr_idx = np.concatenate([np.arange(s.start, s.stop) for s in sl[:ntr]])
    sup = tr_idx[(over[tr_idx] == 0) & (dist[tr_idx] > 0.15)]
    Xe = np.concatenate([phase, params, up], axis=1)
    Ye = np.concatenate([tau, err], axis=1)
    mx, sx = Xe[sup].mean(0), Xe[sup].std(0) + 1e-6
    my, sy = Ye[sup].mean(0), Ye[sup].std(0) + 1e-6
    exp_net = mlp_fit((Xe[sup] - mx) / sx, (Ye[sup] - my) / sy, epochs=60, out=Ye.shape[1], loss="mse", hidden=256)
    Yhat = pred(exp_net, (Xe - mx) / sx) * sy + my
    R = Ye - Yhat
    sup_te = np.concatenate([np.arange(s.start, s.stop) for s in sl[ntr:]])
    sup_te = sup_te[(over[sup_te] == 0) & (dist[sup_te] > 0.15)]
    print(f"expected-load model: supported-tick residual std / signal std = {R[sup_te].std(0).mean() / Ye[sup_te].std(0).mean():.2f} (train {R[sup].std(0).mean() / Ye[sup].std(0).mean():.2f}); "
          f"residual std on supported test ticks {R[sup_te, :10].std():.3f} N.m vs the ~0.02 N.m overhang signature")
    sig = R[sup].std(0) + 1e-6
    # ---- per-episode residual features
    RES = []
    for s in sl:
        r = R[s] / sig
        f1, f2 = ema(r, 0.4), ema(r, 0.1)
        RES.append(np.concatenate([r, f1, f2, (f1 ** 2).mean(1, keepdims=True), (f2 ** 2).mean(1, keepdims=True)], axis=1))
    onec = [x[:, -2] for x in RES]      # C: one-class score = mean squared fast-smoothed standardised residual
    onec_slow = [x[:, -1] for x in RES]
    out_rows = []
    for look in (0, 10):
        ed.LOOK = look
        X, Y, O = ed.load(DATA)
        Xte, Yte = np.concatenate(X[ntr:]), np.concatenate(Y[ntr:])
        pos = Yte > 0.5
        res = {}
        for name, feats in (("A existing features", X), ("B existing + residual", [np.concatenate([a, b], axis=1) for a, b in zip(X, RES)])):
            Xtr = np.concatenate(feats[:ntr]); mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-6
            ytr = np.concatenate(Y[:ntr])
            net = mlp_fit((Xtr - mu) / sd, ytr, pos_w=torch.tensor((1 - ytr.mean()) / max(ytr.mean(), 1e-3)), seed=0, hidden=64)
            sc = [1 / (1 + np.exp(-pred(net, (f - mu) / sd)[:, 0])) for f in feats[ntr:]]
            res[name] = sc
        res["C residual only (one-class)"] = onec[ntr:]
        res["C' residual, slow EMA"] = onec_slow[ntr:]
        print(f"\n=== label: overhang within {look} ticks ({look * 0.05:.2f} s) | positives {pos.mean():.3f} of test ticks")
        for name, sc in res.items():
            s = np.concatenate(sc)
            thr = float(np.quantile(s[~pos], 0.98))
            n, ok, warn, rel = lead_times(sc, O[ntr:], thr)
            print(f"  {name:30s} AUC {auc(s, pos):.3f} | recall at 2% FA {np.mean(s[pos] > thr):.2f} | detected before 3-module overhang {ok}/{n}, median warning {warn:.2f} s, median fire vs first overhang {rel:+.2f} s")


if __name__ == "__main__":
    main()
