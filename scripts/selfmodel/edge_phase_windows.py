"""Are there 'sensing windows' in the gait cycle? d' of the overhang signature (residual of measured torque / tracking error vs the expected gait load) by gait phase and by joint speed.

Uses the edge rollouts (data/rl/edge/wander_data2.npz). Expected-load model as in edge_residual_probe.py (trained on supported ticks of the first 80 % of episodes). For each bin:
noise = std of the residual on supported held-out ticks, shift = mean residual on overhang >= 1 ticks minus mean on supported ticks (all episodes), d' = sqrt(sum_j (shift_j / noise_j)^2) over the 10 joint torques.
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
    tau, err, up, phase, params, dist, over, qd = (z[k] for k in ("tau", "err", "up", "phase", "params", "dist_edge", "overhang", "qd"))
    n_tr = starts[ntr]
    idx = np.arange(len(tau))
    sup_all = (over == 0) & (dist > 0.15)
    Xe = np.concatenate([phase, params, up], axis=1)
    Ye = np.concatenate([tau, err], axis=1)
    tr_sup = idx[:n_tr][sup_all[:n_tr]]
    mx, sx = Xe[tr_sup].mean(0), Xe[tr_sup].std(0) + 1e-6
    my, sy = Ye[tr_sup].mean(0), Ye[tr_sup].std(0) + 1e-6
    net = mlp_fit((Xe[tr_sup] - mx) / sx, (Ye[tr_sup] - my) / sy, epochs=60, out=Ye.shape[1], loss="mse", hidden=256)
    R = (Ye - (pred(net, (Xe - mx) / sx) * sy + my))[:, :10]                    # torque residuals
    te = idx >= n_tr
    theta = np.arctan2(phase[:, 0], phase[:, 1])
    speed = np.abs(qd).mean(1)

    def table(name, key, edges, fmt):
        print(f"\n{name}: d' of the overhang signature (all 10 joint torques combined) | noise = residual std on supported test ticks")
        print(f"  {'bin':>22s}  {'n supported':>11s} {'n overhang':>10s} {'noise (N.m)':>11s} {'shift (N.m)':>11s} {'d_prime':>8s}")
        best = (-1, None)
        for lo, hi in zip(edges[:-1], edges[1:]):
            inb = (key >= lo) & (key < hi)
            s_te = inb & te & sup_all
            sup = inb & sup_all
            ov = inb & (over >= 1)
            if s_te.sum() < 200 or ov.sum() < 100:
                continue
            noise = R[s_te].std(0) + 1e-6
            shift = R[ov].mean(0) - R[sup].mean(0)
            d = float(np.sqrt(((shift / noise) ** 2).sum()))
            print(f"  {fmt(lo, hi):>22s}  {s_te.sum():11d} {ov.sum():10d} {np.sqrt((noise ** 2).mean()):11.3f} {np.sqrt((shift ** 2).mean()):11.3f} {d:8.2f}")
            if d > best[0]:
                best = (d, fmt(lo, hi))
        print(f"  best window: {best[1]} (d' {best[0]:.2f})")

    table("by gait phase (8 bins of the cycle)", theta, np.linspace(-np.pi, np.pi, 9), lambda lo, hi: f"{np.degrees(lo):+4.0f}..{np.degrees(hi):+4.0f} deg")
    q = np.quantile(speed[sup_all], np.linspace(0, 1, 7))
    q[-1] += 1e-6
    table("by mean joint speed (6 quantile bins of supported ticks)", speed, q, lambda lo, hi: f"{lo:4.2f}..{hi:4.2f} rad/s")
    pos = idx[(over >= 1)]
    print(f"\nreference: all-ticks d' = {np.sqrt((((R[over >= 1].mean(0) - R[sup_all].mean(0)) / (R[te & sup_all].std(0) + 1e-6)) ** 2).sum()):.2f}")


if __name__ == "__main__":
    main()
