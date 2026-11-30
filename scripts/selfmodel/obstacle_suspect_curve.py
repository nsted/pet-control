"""Stage 1 on obstacles: how fast and how reliably does proprioception flag an obstacle encounter during a gait, at what false-alarm rate? Same event-level protocol as edge_suspect_curve.py.

Data: data/selfmodel/obstacle_wander.npz (scripts/selfmodel/obstacle_sim.py); split BY ARENA LAYOUT (train layouts 0-31, test 32-39), so the detector is tested on arenas it never saw.
Encounter = first contact tick after >= 1.0 s without obstacle contact. Detection within d s = the fire signal has a rising edge in [t_contact, t_contact + d]. Safe walking = ticks with no obstacle contact
for the next 1.0 s, not in contact, and > 2.0 s after the last contact; false alarms per second = rising edges (1 s refractory) on safe ticks / safe seconds.
Detectors: D  plain max_j |tracking error| (standardised, no model)   A  supervised MLP on the edge-detector features   B  A + expected-load residual features   C  residual alone (one-class)
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
import edge_detector as ed  # noqa: E402
from edge_residual_probe import auc, ema, mlp_fit, pred  # noqa: E402
from edge_suspect_curve import edges, fire_signal  # noqa: E402

import os  # noqa: E402
DATA = Path(os.environ.get("OBS_DATA", "data/selfmodel/obstacle_wander2.npz"))
DT = 0.05
TRAIN_LAYOUTS = 32


def encounters(nc: np.ndarray, gap: int = 20) -> list[int]:
    starts, last = [], -10 ** 9
    for i in np.where(nc > 0)[0]:
        if i - last > gap:
            starts.append(i)
        last = i
    return starts


def safe_mask(nc: np.ndarray) -> np.ndarray:
    n = len(nc)
    near = np.zeros(n, bool)
    for i in np.where(nc > 0)[0]:
        near[max(0, i - 20):min(n, i + 41)] = True              # 1 s before, 2 s after
    return ~near


def main() -> None:
    z = np.load(DATA)
    lens = z["lens"]
    starts = np.concatenate([[0], np.cumsum(lens)])
    sl = [slice(starts[i], starts[i + 1]) for i in range(len(lens))]
    lay = z["layout"]
    tr_ep = [i for i in range(len(lens)) if lay[i] < TRAIN_LAYOUTS]
    te_ep = [i for i in range(len(lens)) if lay[i] >= TRAIN_LAYOUTS]
    nc_all = z["n_contact"]
    tau, err, up, phase, params = (z[k] for k in ("tau", "err", "up", "phase", "params"))
    print(f"episodes: train {len(tr_ep)} test {len(te_ep)} | contact ticks {np.mean(nc_all > 0):.3f}", flush=True)
    # expected-load model on ticks far from any obstacle
    idx = np.concatenate([np.arange(sl[i].start, sl[i].stop) for i in tr_ep])
    clear = idx[(nc_all[idx] == 0) & (z["dist_obs"][idx] > 0.35)]
    Xe = np.concatenate([phase, params, up], axis=1); Ye = np.concatenate([tau, err], axis=1)
    mx, sx, my, sy = Xe[clear].mean(0), Xe[clear].std(0) + 1e-6, Ye[clear].mean(0), Ye[clear].std(0) + 1e-6
    enet = mlp_fit((Xe[clear] - mx) / sx, (Ye[clear] - my) / sy, epochs=40, out=Ye.shape[1], loss="mse", hidden=256)
    R = Ye - (pred(enet, (Xe - mx) / sx) * sy + my)
    sig = R[clear].std(0) + 1e-6
    print(f"expected-load model: residual std on clear ticks {R[clear, :10].std():.3f} N.m (raw torque std {tau[clear].std():.3f})", flush=True)
    feats, resf, onec, drag = [], [], [], []
    for i, s in enumerate(sl):
        feats.append(ed.features(tau[s], err[s], z["qd"][s], up[s], z["gyro"][s], phase[s], params[s]))
        r = R[s] / sig
        f1, f2 = ema(r, 0.4), ema(r, 0.1)
        resf.append(np.concatenate([r, f1, f2, (f1 ** 2).mean(1, keepdims=True), (f2 ** 2).mean(1, keepdims=True)], axis=1))
        onec.append(resf[-1][:, -2])
        drag.append(np.abs(err[s] / (err[clear].std(0) + 1e-6)).max(1))
    print("features built", flush=True)
    nc_ep = [nc_all[s] for s in sl]
    y_now = [(n > 0).astype(np.float32) for n in nc_ep]
    scores = {"D plain |tracking error|": drag, "C residual only": onec}
    for name, fl in (("A supervised", feats), ("B supervised + residual", [np.concatenate([a, b], axis=1) for a, b in zip(feats, resf)])):
        Xtr = np.concatenate([fl[i] for i in tr_ep]); mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-6
        ytr = np.concatenate([y_now[i] for i in tr_ep])
        net = mlp_fit((Xtr - mu) / sd, ytr, pos_w=torch.tensor((1 - ytr.mean()) / max(ytr.mean(), 1e-3)), seed=0, hidden=64)
        scores[name] = [1 / (1 + np.exp(-pred(net, (fl[i] - mu) / sd)[:, 0])) if i in set(te_ep) else None for i in range(len(sl))]
    for name in ("D plain |tracking error|", "C residual only"):
        scores[name] = [scores[name][i] if i in set(te_ep) else None for i in range(len(sl))]
    pos_all = np.concatenate([y_now[i] for i in te_ep]) > 0.5
    print("\nper-tick AUC for 'touching an obstacle now' on unseen arenas: " + " | ".join(f"{k}: {auc(np.concatenate([scores[k][i] for i in te_ep]), pos_all):.3f}" for k in scores), flush=True)
    for name, sc in scores.items():
        safe_scores = np.concatenate([sc[i][safe_mask(nc_ep[i])] for i in te_ep])
        print(f"\n=== {name}")
        print(f"{'debounce':>8s} {'target FA/s':>11s} {'actual FA/s':>11s} | caught within 0.1 s | 0.25 s | 0.5 s | median delay (s) | paused % at 1.5 s pause")
        for m in (1, 3):
            for target in (0.02, 0.05, 0.1, 0.2, 0.5):
                best = None
                for q in np.linspace(0.5, 0.99995, 80):
                    thr = float(np.quantile(safe_scores, q))
                    n_enc, hit = 0, {0.1: 0, 0.25: 0, 0.5: 0}
                    delays, fa, safe_t = [], 0, 0.0
                    for i in te_ep:
                        n = nc_ep[i]
                        fire = fire_signal(sc[i], thr, m)
                        ev = edges(fire)
                        sm = safe_mask(n)
                        fa += int(sm[ev].sum()) if len(ev) else 0
                        safe_t += sm.sum() * DT
                        for t1 in encounters(n):
                            n_enc += 1
                            h = ev[(ev >= t1) & (ev <= t1 + 10)]
                            if len(h):
                                delays.append((h[0] - t1) * DT)
                            for d_ in hit:
                                hit[d_] += int(((ev >= t1) & (ev <= t1 + int(d_ / DT))).any())
                    if fa / max(safe_t, 1e-9) <= target:
                        best = (fa / max(safe_t, 1e-9), hit, n_enc, delays)
                        break
                if best:
                    f_, hit, n_enc, dl = best
                    print(f"{m:8d} {target:11.2f} {f_:11.3f} | {hit[0.1] / n_enc * 100:18.0f}% | {hit[0.25] / n_enc * 100:5.0f}% | {hit[0.5] / n_enc * 100:4.0f}% | {np.median(dl) if dl else float('nan'):16.2f} | {f_ * 1.5 * 100:23.0f}%   (n={n_enc} encounters)", flush=True)


if __name__ == "__main__":
    main()
