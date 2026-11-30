"""Overhang signature by NUMBER OF OVERHANGING MODULES and by joint (not averaged over joints), plus how long the body stays at each stage before the episode ends (the fall).

Expected-load residual as in edge_residual_probe.py. For k = 1..5 overhanging modules: the joint with the largest mean torque shift (raw and residual) vs supported ticks, the noise on that
joint, d' on the best single joint, and the median time from first reaching k modules to the end of the episode.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from edge_residual_probe import DATA, mlp_fit, pred  # noqa: E402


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
    R = (Ye - (pred(net, (Xe - mx) / sx) * sy + my))[:, :10]
    te = idx >= n_tr
    noise = R[te & sup].std(0)
    print(f"noise (residual std on supported test ticks) per joint 1..10 (N.m): {noise.round(3)}")
    print(f"overhang count distribution over overhang ticks: " + ", ".join(f"{k}: {np.mean(over[over > 0] == k):.2f}" for k in range(1, 6)) + f", 6+: {np.mean(over[over > 0] >= 6):.2f}")
    print(f"\n{'k modules':>9s} {'ticks':>6s} | {'max joint shift, residual (N.m)':>31s} {'joint':>5s} {'noise there':>11s} {'best-joint d_prime':>18s} | {'max |raw tau shift| (N.m)':>26s} {'joint':>5s} | {'median s from first reaching k to episode end':>46s}")
    for k in range(1, 6):
        m = over == k if k < 5 else over >= 5
        if m.sum() < 50:
            continue
        shift = R[m].mean(0) - R[sup].mean(0)
        j = int(np.argmax(np.abs(shift)))
        d = np.abs(shift) / (noise + 1e-6)
        rawshift = tau[m].mean(0) - tau[sup].mean(0)
        jr = int(np.argmax(np.abs(rawshift)))
        ends = []
        for i in range(ntr, len(lens)):
            seg = over[starts[i]:starts[i + 1]]
            hit = np.where(seg >= k)[0]
            if len(hit):
                ends.append((len(seg) - hit[0]) * 0.05)
        print(f"{('>=5' if k == 5 else k):>9} {m.sum():6d} | {shift[j]:+31.3f} {j + 1:5d} {noise[j]:11.3f} {d.max():18.2f} | {rawshift[jr]:+26.3f} {jr + 1:5d} | {np.median(ends):46.2f}")
    m3 = over == 3
    print("\nper-joint signed mean torque shift (N.m) with exactly 3 modules overhanging, joints 1..10 (joint 1 next to the head):")
    print("  residual:", (R[m3].mean(0) - R[sup].mean(0)).round(3))
    print("  raw tau :", (tau[m3].mean(0) - tau[sup].mean(0)).round(3))
    print("  mean |shift| over joints (what the earlier 'rms' mixed): ", np.abs(R[m3].mean(0) - R[sup].mean(0)).mean().round(3), " rms:", np.sqrt(((R[m3].mean(0) - R[sup].mean(0)) ** 2).mean()).round(3))


if __name__ == "__main__":
    main()
