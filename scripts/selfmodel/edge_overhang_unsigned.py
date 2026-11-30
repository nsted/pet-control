"""Direction-agnostic overhang signature: the size (not the signed mean) of the expected-load residual, for joint torque and for joint tracking error, by number of overhanging modules.

Statistic = max over the 10 joints of |residual_j| / noise_j (noise = residual std on supported held-out ticks). AUC vs supported ticks; rms growth at the loaded joint.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from edge_residual_probe import DATA, auc, mlp_fit, pred  # noqa: E402


def main() -> None:
    z = np.load(DATA)
    lens = z["lens"]; ntr = int(0.8 * len(lens))
    starts = np.concatenate([[0], np.cumsum(lens)])
    tau, err, up, phase, params, dist, over = (z[k] for k in ("tau", "err", "up", "phase", "params", "dist_edge", "overhang"))
    n_tr = starts[ntr]
    idx = np.arange(len(tau))
    sup = (over == 0) & (dist > 0.15)
    Xe = np.concatenate([phase, params, up], axis=1); Ye = np.concatenate([tau, err], axis=1)
    tr = idx[:n_tr][sup[:n_tr]]
    mx, sx, my, sy = Xe[tr].mean(0), Xe[tr].std(0) + 1e-6, Ye[tr].mean(0), Ye[tr].std(0) + 1e-6
    net = mlp_fit((Xe[tr] - mx) / sx, (Ye[tr] - my) / sy, epochs=60, out=Ye.shape[1], loss="mse", hidden=256)
    R = Ye - (pred(net, (Xe - mx) / sx) * sy + my)
    te = idx >= n_tr
    noise = R[te & sup].std(0) + 1e-6
    Z = np.abs(R) / noise
    stats = {"torque: max_j |res|/noise": Z[:, :10].max(1), "tracking error: max_j |res|/noise": Z[:, 10:].max(1), "both: max over 20 channels": Z.max(1),
             "energy: rms of all 20 standardised": np.sqrt((Z ** 2).mean(1))}
    neg = te & sup
    print(f"noise: torque {noise[:10].mean():.3f} N.m, tracking error {noise[10:].mean():.3f} rad (mean over joints)\n")
    print(f"{'statistic':42s} " + " ".join(f"AUC k={k}" if k < 5 else "AUC k>=5" for k in range(1, 6)))
    for name, s in stats.items():
        row = []
        for k in range(1, 6):
            pos = te & ((over == k) if k < 5 else (over >= 5))
            row.append(f"{auc(np.concatenate([s[pos], s[neg]]), np.concatenate([np.ones(pos.sum(), bool), np.zeros(neg.sum(), bool)])):8.3f}")
        print(f"{name:42s} " + " ".join(row))
    print("\nmean over test ticks of the loudest joint (N.m for torque, rad for error), supported vs k overhanging:")
    for lab, sl in (("torque", slice(0, 10)), ("error ", slice(10, 20))):
        sup_v = np.abs(R[neg][:, sl]).max(1).mean()
        row = []
        for k in range(1, 6):
            pos = te & ((over == k) if k < 5 else (over >= 5))
            row.append(np.abs(R[pos][:, sl]).max(1).mean())
        print(f"  {lab}: supported {sup_v:.3f} | " + " | ".join(f"k={k if k < 5 else '>=5'}: {v:.3f}" for k, v in zip(range(1, 6), row)))


if __name__ == "__main__":
    main()
