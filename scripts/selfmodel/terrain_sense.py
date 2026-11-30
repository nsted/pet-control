"""Terrain sensing and the SENSED gait switch (proprioception only): can the robot tell hills from flat ground while walking, and does a switch driven by that estimate recover the oracle's gain?

1. Collect: 120 mixed arenas (terrain_switch.mixed_terrain), 24 s each, the robot switches RANDOMLY between the library gait and the hill (specialist) gait every 2-4 s so the sensor sees both. Per tick: joint torque, tracking error, joint velocity, IMU gravity direction, gyro, CPG phase, which gait is running, plus 0.5 s window statistics (mean / std of torque, mean of error, mean / std of gravity direction). Label: the true patch mask at the body centre > 0.5 (hills).
2. Train an MLP on arenas 0-95, test on 96-119: per-tick AUC raw and after 1 s smoothing.
3. Sensed switch: smoothed probability with hysteresis (hill gait on above 0.6, back to the library gait below 0.4), 96 arenas (the oracle test's seeds), compared with library / hill / oracle (re-measured here).

    python scripts/selfmodel/terrain_sense.py --hill _spec --workers 8
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import sys
from collections import deque
from multiprocessing import get_context
from pathlib import Path

import numpy as np
import torch
from sklearn.metrics import roc_auc_score

sys.path.insert(0, str(Path(__file__).resolve().parent))
import terrain_switch as TS  # noqa: E402
from edge_residual_probe import mlp_fit, pred  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402

from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402
from petctl.sim.terrain import generate_terrain  # noqa: E402

DT, WIN = 0.05, 10
_S: dict = {}


class Feat:
    def __init__(self) -> None:
        self.tau, self.err, self.up = deque(maxlen=WIN), deque(maxlen=WIN), deque(maxlen=WIN)

    def __call__(self, tau, err, qd, up, gyro, phase, hill_gait) -> np.ndarray:
        self.tau.append(np.abs(tau)); self.err.append(err); self.up.append(up)
        t, e, u = np.array(self.tau), np.array(self.err), np.array(self.up)
        return np.concatenate([tau, err, qd * 0.3, up, gyro * 0.3, phase, [float(hill_gait)], t.mean(0), t.std(0), e.mean(0), u.mean(0), u.std(0)])


def setup(p_hill, p_lib, net_state=None, mu=None, sd=None):
    if "sim" not in _S:
        _S["sim"] = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=generate_terrain(0.0, 0, rolling=True)))
        _S["g"] = R7Gaits(["data/rl/gait_search/r7"])
    g = _S["g"]
    g.table["lib"] = {"params": np.array(p_lib, float), "v": np.zeros(3), "score": 0.0}
    g.table["hill"] = {"params": np.array(p_hill, float), "v": np.zeros(3), "score": 0.0}
    if net_state is not None and "net" not in _S:
        n_in = len(mu)
        net = torch.nn.Sequential(torch.nn.Linear(n_in, 128), torch.nn.ReLU(), torch.nn.Linear(128, 128), torch.nn.ReLU(), torch.nn.Linear(128, 1))
        net.load_state_dict(net_state); _S["net"], _S["mu"], _S["sd"] = net, mu, sd


def episode(job):
    kind, seed, p_hill, p_lib, net_state, mu, sd = job
    setup(p_hill, p_lib, net_state, mu, sd)
    sim, g = _S["sim"], _S["g"]
    d = sim.data
    terr, w = TS.mixed_terrain(seed)
    sim.set_terrain(terr); sim.step(np.zeros(10), 0.8); g.reset(sim.joint_pos())
    fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
    rng = np.random.default_rng(seed)
    feat, prev_tgt = Feat(), sim.joint_pos().copy()
    hill_gait, t_switch, prob, use_hill_ticks = False, 0.0, 0.0, 0
    X, Y, pos = [], [], []
    for i in range(int(TS.SECONDS / DT)):
        com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
        wm = TS.mask_at(w, com[0], com[1])
        tau, q, qd = sim.joint_torque().copy(), sim.joint_pos().copy(), sim.joint_vel().copy()
        up = d.site_xmat[sim.imu_id].reshape(3, 3)[2, :].copy(); gyro = d.sensor("gyro").data.copy()
        f = feat(tau, prev_tgt - q, qd, up, gyro, np.array([math.sin(g.phase), math.cos(g.phase)]), hill_gait)
        if kind == "collect":
            if i * DT >= t_switch:
                hill_gait, t_switch = bool(rng.random() < 0.5), i * DT + rng.uniform(2.0, 4.0)
            X.append(f); Y.append(float(wm > 0.5))
        elif kind == "sensed":
            with torch.no_grad():
                p_now = float(torch.sigmoid(_S["net"](torch.tensor(((f - _S["mu"]) / _S["sd"])[None], dtype=torch.float32))))
            prob = 0.9 * prob + 0.1 * p_now if i else p_now                            # about 0.5 s time constant at 20 Hz... (alpha 0.1 -> 10 ticks = 0.5 s)
            if not hill_gait and prob > 0.6:
                hill_gait = True
            elif hill_gait and prob < 0.4:
                hill_gait = False
        elif kind == "oracle":
            hill_gait = wm > 0.5
        elif kind == "library":
            hill_gait = False
        elif kind == "hill":
            hill_gait = True
        use_hill_ticks += int(hill_gait)
        prev_tgt = g.step_named("hill" if hill_gait else "lib")
        sim.step(prev_tgt, DT)
        pos.append(com[:2].copy())
        if not np.isfinite(d.qpos).all():
            return None
    k0 = int(4.0 / DT)
    return {"X": np.array(X), "Y": np.array(Y), "v": float((pos[-1] - pos[k0]) @ fwd0) / (TS.SECONDS - 4.0), "use_hill": use_hill_ticks / int(TS.SECONDS / DT)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hill", default="_spec")
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    p_hill = json.loads(Path(f"data/selfmodel/terrain_gait_forward{a.hill}.json").read_text())["params"]
    p_lib = max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"]
    with get_context("spawn").Pool(a.workers) as pool:
        eps = [e for e in pool.map(episode, [("collect", 50000 + 11 * k, p_hill, p_lib, None, None, None) for k in range(120)]) if e is not None]
        Xtr, Ytr = np.concatenate([e["X"] for e in eps[:96]]), np.concatenate([e["Y"] for e in eps[:96]])
        mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-6
        net = mlp_fit((Xtr - mu) / sd, Ytr, pos_w=torch.tensor((1 - Ytr.mean()) / max(Ytr.mean(), 1e-3)), seed=0, hidden=128)
        torch.save({"state": net.state_dict(), "mu": mu, "sd": sd, "hill": a.hill}, f"data/selfmodel/terrain_sensor{a.hill}.pt")
        raw, sm, ys = [], [], []
        for e in eps[96:]:
            pr = 1 / (1 + np.exp(-pred(net, (e["X"] - mu) / sd)[:, 0])); acc, s = pr[0], np.zeros_like(pr)
            for i in range(len(pr)):
                acc = 0.9 * acc + 0.1 * pr[i]; s[i] = acc
            raw.append(pr); sm.append(s); ys.append(e["Y"])
        auc_raw, auc_sm = roc_auc_score(np.concatenate(ys), np.concatenate(raw)), roc_auc_score(np.concatenate(ys), np.concatenate(sm))
        print(f"SENSE terrain sensor on held-out arenas: per-tick AUC {auc_raw:.3f}, after 0.5 s smoothing {auc_sm:.3f} (hill share of ticks {np.concatenate(ys).mean():.2f})", flush=True)
        seeds = [40000 + 7 * k for k in range(96)]
        state = {k: v for k, v in net.state_dict().items()}
        for kind in ("library", "hill", "oracle", "sensed"):
            res = [r for r in pool.map(episode, [(kind, s, p_hill, p_lib, state, mu, sd) for s in seeds]) if r is not None]
            v = np.array([r["v"] for r in res]) * 100
            print(f"SENSE {kind:8s}: {v.mean():5.1f} +- {v.std() / math.sqrt(len(v)):.1f} cm/s (hill gait used {np.mean([r['use_hill'] for r in res]) * 100:.0f}% of the time), n = {len(v)}", flush=True)
    print("SENSE_DONE", flush=True)


if __name__ == "__main__":
    main()
