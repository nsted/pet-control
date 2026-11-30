"""Rest test (docs/plans/EDGE_AVOIDANCE.md): does a HELD posture reveal edge overhang? The 1.5 m x 0.25 m platform of scripts/rl/edge_sim.py, robot placed with exactly k modules beyond the edge
(random heading, friction and lateral position), joint targets held, readings averaged over the last second after settling (torque as the MIT reply would quantise it, tracking error = target - q).

    python scripts/selfmodel/edge_rest_test.py collect --out data/selfmodel/edge_rest.npz
    python scripts/selfmodel/edge_rest_test.py analyze --out data/selfmodel/edge_rest.npz
Two posture sets: 'straight' (q = 0, a designed rest posture, expected load ~ constant) and 'random' (q ~ U(-0.4, 0.4): a generic posture, needs a learned expected-load model).
"""

from __future__ import annotations

import argparse
import math
import sys
from multiprocessing import get_context
from pathlib import Path

import mujoco
import numpy as np

from petctl.rl.config import MIT_TORQUE_Q_NM
from petctl.sim.model_builder import BuildParams, PetSim

H, HALF, NJ, N = 0.25, 0.75, 10, 11
_S: dict = {}


def sim() -> PetSim:
    if "s" not in _S:
        _S["s"] = PetSim(BuildParams(n_modules=N, cap_nm=(0.5,) * NJ, dt=0.004, obstacles=(("box", 0.0, 0.0, 0.0, HALF, HALF),), extra={"obstacle_half_h": H / 2}))
        m = _S["s"].model
        _S["obs"] = [g for g in range(m.ngeom) if m.geom(g).name.startswith("obs")]
        _S["mu0"] = m.geom_friction[_S["obs"], 0].copy()
    return _S["s"]


def positions(s: PetSim) -> np.ndarray:
    return s.data.xipos[s.m0_id:s.m0_id + N]


def trial(args: tuple) -> dict:
    """One held-posture trial: posture set, requested overhang count k, seed."""
    kind, k, seed = args
    s, rng = sim(), np.random.default_rng(seed)
    d = s.data
    q_hold = np.zeros(NJ) if kind == "straight" else rng.uniform(-0.4, 0.4, NJ)
    s.model.geom_friction[_S["obs"], 0] = _S["mu0"] * rng.uniform(0.9, 1.3)
    for _ in range(40):
        s.reset(q_hold)
        yaw = rng.uniform(-math.pi, math.pi)
        roll = math.radians(float(rng.choice([0.0, 120.0, 240.0])))           # a triangular prism rests flat at these rolls; at 0 / 180 deg every joint axis lies in the vertical plane through the chain
        qyaw, qroll, qh = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]), np.array([math.cos(roll / 2), math.sin(roll / 2), 0, 0]), np.zeros(4)
        mujoco.mju_mulQuat(qh, qyaw, qroll)
        d.qpos[3:7] = qh
        d.qpos[0:3] = [0.0, 0.0, s.z0 + H + 0.03]
        mujoco.mj_forward(s.model, d)
        p = positions(s)
        y = rng.uniform(-0.3, 0.3)
        if k == 0:
            x = rng.uniform(-0.3, 0.3)
        else:
            xs = np.sort(p[:, 0])[::-1]
            x = HALF + 0.004 - xs[k - 1] if k < N else 0.0
        d.qpos[0], d.qpos[1] = x, y
        mujoco.mj_forward(s.model, d)
        p = positions(s)
        n_out = int(((np.abs(p[:, 0]) > HALF) | (np.abs(p[:, 1]) > HALF)).sum())
        if n_out == k:
            break
    else:
        return {"ok": False}
    fell = False
    s.step(q_hold, 2.0)
    rows = []
    for _ in range(20):
        s.step(q_hold, 0.05)
        if positions(s)[:, 2].min() < H - 0.08:
            fell = True
            break
        tau = np.round(s.joint_torque() / MIT_TORQUE_Q_NM) * MIT_TORQUE_Q_NM
        rows.append(np.concatenate([tau, q_hold - s.joint_pos(), d.site_xmat[s.imu_id].reshape(3, 3)[2, :]]))
    if len(rows) < 10:
        return {"ok": True, "fell": True, "k": k, "kind": kind}
    r = np.mean(rows, axis=0)
    return {"ok": True, "fell": fell, "k": k, "kind": kind, "tau": r[:NJ], "err": r[NJ:2 * NJ], "up": r[2 * NJ:], "q": q_hold, "roll": round(math.degrees(roll)), "tau_sd": np.std(rows, axis=0)[:NJ]}


def collect(out: Path, workers: int) -> None:
    jobs = []
    seed = 0
    for kind, n_sup, n_k in (("straight", 400, 150), ("random", 2600, 220)):
        for k in range(0, 6):
            for _ in range(n_sup if k == 0 else n_k):
                jobs.append((kind, k, seed)); seed += 1
    with get_context("spawn").Pool(workers) as pool:
        res = pool.map(trial, jobs, chunksize=8)
    ok = [r for r in res if r.get("ok")]
    done = [r for r in ok if "tau" in r]
    np.savez_compressed(out, kind=np.array([r["kind"] for r in ok]), k=np.array([r["k"] for r in ok]), fell=np.array([r["fell"] for r in ok]),
                        d_kind=np.array([r["kind"] for r in done]), d_k=np.array([r["k"] for r in done]), tau=np.array([r["tau"] for r in done]), err=np.array([r["err"] for r in done]),
                        up=np.array([r["up"] for r in done]), q=np.array([r["q"] for r in done]), roll=np.array([r["roll"] for r in done]))
    print(f"{len(ok)}/{len(jobs)} placed, {len(done)} held for >= 0.5 s")


def auc(pos, neg):
    s = np.concatenate([pos, neg]); r = np.empty(len(s)); r[np.argsort(s)] = np.arange(len(s))
    return float((r[:len(pos)].sum() - len(pos) * (len(pos) - 1) / 2) / (len(pos) * len(neg)))


def analyze(out: Path) -> None:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from edge_residual_probe import mlp_fit, pred
    z = np.load(out)
    kind, k, fell = z["kind"], z["k"], z["fell"]
    print("fell / not held for 0.5 s, by posture set and requested overhang k:")
    for kd in ("straight", "random"):
        print(f"  {kd:9s} " + "  ".join(f"k={kk}: {np.mean(fell[(kind == kd) & (k == kk)]):.2f} (n={np.sum((kind == kd) & (k == kk))})" for kk in range(6)))
    dk, dkk, tau, err, up, q, roll = z["d_kind"], z["d_k"], z["tau"], z["err"], z["up"], z["q"], z["roll"]
    fin = np.isfinite(tau).all(1) & np.isfinite(err).all(1) & np.isfinite(up).all(1) & (np.abs(tau).max(1) < 5)      # drop numerically unstable trials
    print(f"dropped {int((~fin).sum())} non-finite / unstable trials")
    dk, dkk, tau, err, up, q, roll = dk[fin], dkk[fin], tau[fin], err[fin], up[fin], q[fin], roll[fin]
    for gname, gsel in (("roll 0 (axes in the vertical plane)", roll == 0), ("roll 120 / 240 (axes tilted)", roll != 0)):
        print(f"\n=== STRAIGHT rest posture (q = 0), {gname}: no model needed. loudest joint, mean over trials")
        m = (dk == "straight") & gsel
        for lab, a in (("torque (N.m)", tau), ("track err (rad)", err)):
            loud = np.abs(a).max(1)
            sup = loud[m & (dkk == 0)]
            print(f"  {lab:16s} supported {sup.mean():.3f} +- {sup.std():.3f} | " + " | ".join(f"k={kk}: {loud[m & (dkk == kk)].mean():.3f}" for kk in range(1, 6)))
            print(f"  {'AUC vs supported':16s} " + " | ".join(f"k={kk}: {auc(loud[m & (dkk == kk)], sup):.3f}" for kk in range(1, 6)))
    print("\n=== RANDOM rest postures: expected-load model trained on supported postures (q, IMU gravity direction -> torque, error)")
    m = dk == "random"
    X = np.concatenate([q, up], axis=1)
    sup_i = np.where(m & (dkk == 0))[0]
    rng = np.random.default_rng(0); rng.shuffle(sup_i)
    ntr = int(0.8 * len(sup_i)); tr, te = sup_i[:ntr], sup_i[ntr:]
    Y = np.concatenate([tau, err], axis=1)
    mx, sx, my, sy = X[tr].mean(0), X[tr].std(0) + 1e-6, Y[tr].mean(0), Y[tr].std(0) + 1e-6
    net = mlp_fit((X[tr] - mx) / sx, (Y[tr] - my) / sy, epochs=150, out=Y.shape[1], loss="mse", hidden=128)
    R = Y - (pred(net, (X - mx) / sx) * sy + my)
    noise = R[te].std(0) + 1e-6
    print(f"  held-out supported: raw torque std {tau[te].std():.3f} N.m, residual std {R[te, :NJ].std():.3f} N.m ({len(te)} postures, {ntr} used to train)")
    for lab, sl in (("torque residual", slice(0, NJ)), ("error residual ", slice(NJ, 2 * NJ))):
        z_ = (np.abs(R[:, sl]) / noise[sl]).max(1)
        sup = z_[te]
        print(f"  {lab}: max_j |res|/noise  supported {sup.mean():.2f} | " + " | ".join(f"k={kk}: {z_[m & (dkk == kk)].mean():.2f}" for kk in range(1, 6)))
        print(f"  {'AUC vs supported':16s}           " + " | ".join(f"k={kk}: {auc(z_[m & (dkk == kk)], sup):.3f}" for kk in range(1, 6)))
    zz = (np.abs(R) / noise).max(1)
    print("  both channels   AUC: " + " | ".join(f"k={kk}: {auc(zz[m & (dkk == kk)], zz[te]):.3f}" for kk in range(1, 6)))
    for gname, gsel in (("roll 0", roll == 0), ("roll 120/240", roll != 0)):
        print(f"  both channels, {gname:12s} AUC vs supported of the same roll: " + " | ".join(f"k={kk}: {auc(zz[m & gsel & (dkk == kk)], zz[np.intersect1d(te, np.where(gsel)[0])]):.3f}" for kk in range(1, 6)))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("collect", "analyze", "smoke"))
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/edge_rest.npz"))
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    if a.mode == "smoke":
        import time
        t0 = time.time()
        for kk in (0, 1, 2, 3):
            r = trial(("straight", kk, kk))
            print(kk, "ok" if r.get("ok") else "NOT PLACED", "fell" if r.get("fell") else "", np.round(np.abs(r["tau"]).max(), 3) if "tau" in r else "", np.round(np.abs(r["err"]).max(), 3) if "tau" in r else "")
        print(f"{(time.time() - t0) / 4:.2f} s per trial")
    elif a.mode == "collect":
        a.out.parent.mkdir(parents=True, exist_ok=True)
        collect(a.out, a.workers)
    else:
        analyze(a.out)
