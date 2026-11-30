"""Stage 1 of the ledge behaviour (suspect while moving): event-level trade-off between catching an approach in time and false alarms during safe walking.

Detector: the supervised in-gait detector (features of scripts/rl/edge_detector.py, label 'overhang >= 1 within LOOK ticks'), optionally plus the expected-load residual features.
Event-level metrics on held-out episodes (data/rl/edge/wander_data2.npz):
  detection  = the detector (debounced over m consecutive ticks) fires at least once between 1.0 s before the first overhanging module and the moment the 2nd module goes over;
  false alarm rate = refractory-1 s rising edges of the fire signal per second of 'safe walking' (all ticks more than 1.0 s before the first overhanging module);
  paused fraction = false alarms per second x pause length (default 1.5 s).
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
import edge_detector as ed  # noqa: E402
from edge_residual_probe import DATA, ema, mlp_fit, pred  # noqa: E402

DT = 0.05


def fire_signal(score: np.ndarray, thr: float, m: int) -> np.ndarray:
    above = (score > thr).astype(int)
    if m <= 1:
        return above.astype(bool)
    c = np.convolve(above, np.ones(m, int), "full")[:len(above)]
    return c >= m


def edges(fire: np.ndarray, refractory: int = 20) -> np.ndarray:
    out, last = [], -10 ** 9
    for i in np.where(fire & ~np.concatenate([[False], fire[:-1]]))[0]:
        if i - last >= refractory:
            out.append(i); last = i
    return np.array(out, int)


def evaluate(scores: list[np.ndarray], O: list[np.ndarray], thr: float, m: int, lead_s: float = 1.0) -> tuple[float, float, float]:
    """(detection prob, false alarms per second of safe walking, median seconds between the first fire and the 2nd module going over)."""
    det, n, fa, safe_t, warn = 0, 0, 0, 0.0, []
    L = int(lead_s / DT)
    for s, oh in zip(scores, O):
        i1 = np.where(oh >= 1)[0]
        if len(i1) == 0:
            continue
        i2 = np.where(oh >= 2)[0]
        t2 = i2[0] if len(i2) else len(oh) - 1
        fire = fire_signal(s, thr, m)
        n += 1
        ev = edges(fire)
        safe_end = max(i1[0] - L, 0)
        fa += int((ev < safe_end).sum()); safe_t += safe_end * DT
        hit = ev[(ev >= max(i1[0] - L, 0)) & (ev <= t2)]
        if len(hit):
            det += 1; warn.append((t2 - hit[0]) * DT)
    return det / max(n, 1), fa / max(safe_t, 1e-9), float(np.median(warn)) if warn else float("nan")


def main() -> None:
    z = np.load(DATA)
    lens = z["lens"]; ntr = int(0.8 * len(lens))
    starts = np.concatenate([[0], np.cumsum(lens)])
    sl = [slice(starts[i], starts[i + 1]) for i in range(len(lens))]
    tau, err, up, phase, params, dist, over = (z[k] for k in ("tau", "err", "up", "phase", "params", "dist_edge", "overhang"))
    idx = np.arange(len(tau)); n_tr = starts[ntr]
    sup = (over == 0) & (dist > 0.15)
    Xe = np.concatenate([phase, params, up], axis=1); Ye = np.concatenate([tau, err], axis=1)
    tr = idx[:n_tr][sup[:n_tr]]
    mx, sx, my, sy = Xe[tr].mean(0), Xe[tr].std(0) + 1e-6, Ye[tr].mean(0), Ye[tr].std(0) + 1e-6
    enet = mlp_fit((Xe[tr] - mx) / sx, (Ye[tr] - my) / sy, epochs=60, out=Ye.shape[1], loss="mse", hidden=256)
    R = Ye - (pred(enet, (Xe - mx) / sx) * sy + my)
    sig = R[tr].std(0) + 1e-6
    RES = []
    for s in sl:
        r = R[s] / sig
        f1, f2 = ema(r, 0.4), ema(r, 0.1)
        RES.append(np.concatenate([r, f1, f2, (f1 ** 2).mean(1, keepdims=True), (f2 ** 2).mean(1, keepdims=True)], axis=1))
    for look in (10, 20):
        ed.LOOK = look
        X, Y, O = ed.load(DATA)
        for name, feats in (("A existing features", X), ("B existing + residual", [np.concatenate([a, b], axis=1) for a, b in zip(X, RES)])):
            Xtr = np.concatenate(feats[:ntr]); mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-6
            ytr = np.concatenate(Y[:ntr])
            net = mlp_fit((Xtr - mu) / sd, ytr, pos_w=torch.tensor((1 - ytr.mean()) / max(ytr.mean(), 1e-3)), seed=0, hidden=64)
            sc = [1 / (1 + np.exp(-pred(net, (f - mu) / sd)[:, 0])) for f in feats[ntr:]]
            allneg = np.concatenate([s[y < 0.5] for s, y in zip(sc, Y[ntr:])])
            print(f"\n=== {name} | trained with label 'overhang within {look * DT:.1f} s' | {len(sc)} held-out episodes")
            print(f"{'debounce':>8s} {'target FA/s':>11s} {'actual FA/s':>11s} {'caught before 2nd module':>25s} {'median warning (s)':>19s} {'paused % at 1.5 s pause':>24s}")
            for m_ in (1, 3, 6):
                for target in (0.05, 0.1, 0.2, 0.5, 1.0):
                    best = None
                    for q in np.linspace(0.30, 0.9995, 60):
                        thr = float(np.quantile(allneg, q))
                        d_, f_, w_ = evaluate(sc, O[ntr:], thr, m_)
                        if f_ <= target:
                            best = (d_, f_, w_)
                            break
                    if best:
                        print(f"{m_:8d} {target:11.2f} {best[1]:11.3f} {best[0] * 100:24.0f}% {best[2]:19.2f} {best[1] * 1.5 * 100:23.0f}%")


if __name__ == "__main__":
    main()
