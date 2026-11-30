"""End-to-end ledge routine on the rate-limited gaits: SUSPECT (the in-gait detector, proprioception only) -> FREEZE 1 s -> ESCAPE (the gait searched for the robot's resting roll, 4 s, roll estimated from the
IMU gravity direction) -> cool-down 3 s -> wander again. Compared with no response and with an ORACLE trigger (true overhang count >= 1) using the same freeze + escape.

Detector: MLP on the edge_detector features (current tick + 0.5 s window), trained on data/selfmodel/edge_wander_r7.npz (first 320 episodes, label 'overhang within 1.0 s'); threshold set on the other 80 episodes
for about 0.18 false alarms per second. Metrics over 100 held-out 60 s wander episodes (platform 1.5 m x 25 cm): fall rate, median time to fall, triggers, false triggers (no overhang and > 0.2 m from the edge),
fraction of time spent responding, path length.

    python scripts/selfmodel/ledge_routine.py
"""

from __future__ import annotations

import json
import os
import math
import sys
from collections import deque
from multiprocessing import get_context
from pathlib import Path

import mujoco
import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
import edge_detector as ed  # noqa: E402
import edge_residual_probe as ERP  # noqa: E402
import edge_sim_r7 as ES  # noqa: E402
import edge_suspect_curve as ESC  # noqa: E402
import ledge_escape_search as LE  # noqa: E402
from edge_sim import Wander  # noqa: E402

from petctl.rl.config import MIT_TORQUE_Q_NM  # noqa: E402
from petctl.rl.cpg import CPG  # noqa: E402

DT, H, HALF, NJ, N = ES.DT, ES.H, ES.HALF, ES.NJ, ES.N
WIN = 10
_W: dict = {}
_CB = None                                                            # optional per-tick hook (video): _CB(sim, mode, i, over, fell)


class OnlineFeatures:
    """Incremental version of edge_detector.features (same 82 numbers)."""

    def __init__(self) -> None:
        self.tau, self.err, self.up = deque(maxlen=WIN), deque(maxlen=WIN), deque(maxlen=WIN)

    def __call__(self, tau, err, qd, up, gyro, phase, params) -> np.ndarray:
        self.tau.append(np.abs(tau)); self.err.append(err); self.up.append(up)
        inst = np.concatenate([tau, err, qd * 0.3, up, gyro * 0.3, phase, params])
        t = np.array(self.tau)
        return np.concatenate([inst, t.mean(0), t.std(0), np.array(self.err).mean(0), np.array(self.up).mean(0)])


def roll_centres() -> np.ndarray:
    """Tail-IMU gravity direction of the straight resting body at the three rolls (calibration)."""
    s = LE.E.sim()
    out = []
    for roll in (0.0, 120.0, 240.0):
        LE.place(s, 1, roll, 0.0); s.step(np.zeros(NJ), 1.0)
        out.append(s.data.site_xmat[s.imu_id].reshape(3, 3)[2, :].copy())
    return np.array(out)


def init_worker(net_state, mu, sd, thr, centres, esc_params) -> None:
    _W.update(net=net_state, mu=mu, sd=sd, thr=thr, centres=centres, esc=esc_params)
    net = torch.nn.Sequential(torch.nn.Linear(len(mu), 64), torch.nn.ReLU(), torch.nn.Linear(64, 64), torch.nn.ReLU(), torch.nn.Linear(64, 1))
    net.load_state_dict(net_state)
    _W["model"] = net


def run(job: tuple[int, str]) -> dict:
    seed, cond = job[0], job[1]
    rp = job[2] if len(job) > 2 else {}
    freeze_s, escape_s, cooldown_s, thr_use = rp.get("freeze", 1.0), rp.get("escape", 4.0), rp.get("cooldown", 3.0), rp.get("thr", None)
    if "sim" not in ES._S:
        ES.run(seed, 0.1)
    sim, g = ES._S["sim"], ES._S["g"]
    d = sim.data
    rng = np.random.default_rng(seed)
    sim.reset()
    mu = float(rng.uniform(1.0, 1.3))
    for gi in range(sim.model.ngeom):
        if sim.model.geom(gi).name.startswith("obs"):
            sim.model.geom_friction[gi, 0] = mu
    x, y, yaw = rng.uniform(-0.35, 0.35), rng.uniform(-0.35, 0.35), rng.uniform(-math.pi, math.pi)
    d.qpos[0], d.qpos[1], d.qpos[2] = x, y, d.qpos[2] + H + 0.004
    d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    sim.step(np.zeros(NJ), 0.8)
    g.reset(sim.joint_pos())
    ctrl = Wander(); ctrl.reset(rng)
    feat = OnlineFeatures()
    cpg_e = CPG(NJ, smooth_hz=0.0)
    prev_tgt = sim.joint_pos().copy()
    mode, t_mode, cool = "wander", 0.0, 0.0
    n_trig = n_false = 0
    t_probe, loud, pri = 0.0, [], 0
    resp_ticks = 0
    path, last = 0.0, d.xipos[sim.m0_id:sim.m0_id + N].mean(0)[:2].copy()
    fell, t_fall = False, None
    for i in range(int(60.0 / DT)):
        tau, q, qd = sim.joint_torque().copy(), sim.joint_pos().copy(), sim.joint_vel().copy()
        up = d.site_xmat[sim.imu_id].reshape(3, 3)[2, :].copy()
        gyro = d.sensor("gyro").data.copy()
        p = d.xipos[sim.m0_id:sim.m0_id + N]
        over = int(((np.abs(p[:, 0]) > HALF) | (np.abs(p[:, 1]) > HALF)).sum())
        dist = float(HALF - max(abs(p[:, :2].mean(0)[0]), abs(p[:, :2].mean(0)[1])))
        cmd = np.asarray(ctrl.step({"t": i * DT}, {}), float)
        if cond == "slow":
            cmd = cmd * rp.get("scale", 1.0)                                   # control: same wander, slower, no detector
        f = feat(tau, prev_tgt - q, qd, up, gyro, np.array([math.sin(g.phase), math.cos(g.phase)]), g.params)
        fire = False
        if cond not in ("none", "slow") and mode == "wander" and cool <= 0:                                  # conds: none | slow | oracle | detector | detstand (detector, stand instead of escape) | random | randstand
            if cond == "oracle":
                fire = over >= 1
            elif cond == "probe":
                fire = False                                                     # pause-and-probe: handled below (no continuous detector)
            elif cond in ("random", "randstand"):
                fire = bool(rng.random() < rp["p"])                              # control: escape bursts at random times, no detector
            else:
                with torch.no_grad():
                    s = float(torch.sigmoid(_W["model"](torch.tensor(((f - _W["mu"]) / _W["sd"])[None], dtype=torch.float32))))
                fire = s > (_W["thr"] if thr_use is None else thr_use)
        if cond == "probe" and mode == "wander" and cool <= 0 and i * DT - t_probe >= rp["period"]:
            mode, t_mode = "pstand", 0.0
        if fire:
            mode, t_mode = "freeze", 0.0
            n_trig += 1
            n_false += int(over == 0 and dist > 0.2)
        if mode == "freeze":
            t_mode += DT; resp_ticks += 1
            tgt = g.step(np.zeros(3))
            if t_mode >= freeze_s:
                sc = _W["centres"] @ up / (np.linalg.norm(up) + 1e-9)
                ri = int(np.argmax(sc))
                cpg_e.reset(np.asarray(rp.get("esc", _W["esc"])[ri], float), 0.0)
                mode, t_mode = "escape", 0.0
        elif mode == "pstand":                                                       # pause-and-probe step 1: stand still, estimate the resting roll
            t_mode += DT; resp_ticks += 1
            tgt = g.step(np.zeros(3))
            if t_mode >= 0.5:
                pri = int(np.argmax(_W["centres"] @ up / (np.linalg.norm(up) + 1e-9)))
                mode, t_mode, loud = "pose", 0.0, []
        elif mode == "pose":                                                         # step 2: slew to the searched rest posture, hold, read the loudest joint torque
            t_mode += DT; resp_ticks += 1
            tgt = prev_tgt + np.clip(np.asarray(rp["probe_q"], float) - prev_tgt, -7.0 * DT, 7.0 * DT)
            if t_mode >= 1.2:
                loud.append(float(np.abs(np.round(tau / MIT_TORQUE_Q_NM) * MIT_TORQUE_Q_NM).max()))
            if t_mode >= 1.7:
                if float(np.mean(loud)) > rp["probe_thr"][pri]:
                    n_trig += 1
                    n_false += int(over == 0 and dist > 0.2)
                    cpg_e.reset(np.asarray(rp.get("esc", _W["esc"])[pri], float), 0.0)
                    mode, t_mode = "escape", 0.0
                else:
                    mode, t_mode, t_probe = "wander", 0.0, i * DT
                    g.reset(sim.joint_pos())
        elif mode == "escape":
            t_mode += DT; resp_ticks += 1
            if cond in ("randstand", "detstand"):
                tgt = g.step(np.zeros(3))                                        # control: just stand for the escape time
            else:
                raw = cpg_e.step(DT, np.asarray(cpg_e.x, float))
                tgt = prev_tgt + np.clip(raw - prev_tgt, -7.0 * DT, 7.0 * DT)
            if t_mode >= escape_s:
                mode, t_mode, cool = "wander", 0.0, cooldown_s
                t_probe = i * DT
                g.reset(sim.joint_pos())
        else:
            tgt = g.step(cmd)
            cool = max(0.0, cool - DT)
        prev_tgt = tgt
        sim.step(tgt, DT)
        if _CB is not None:
            _CB(sim, mode, i, over, False)
        c = d.xipos[sim.m0_id:sim.m0_id + N].mean(0)[:2]
        path += float(np.linalg.norm(c - last)); last = c.copy()
        if d.xipos[sim.m0_id:sim.m0_id + N][:, 2].min() < H - 0.08 or not np.isfinite(d.qpos).all():
            fell, t_fall = True, i * DT
            break
    return {"fell": fell, "t_fall": t_fall, "n_trig": n_trig, "n_false": n_false, "resp_frac": resp_ticks / max(i + 1, 1), "path": path, "seconds": (i + 1) * DT}


def build() -> tuple:
    data = os.environ.get("LEDGE_DATA", "data/selfmodel/edge_wander_r7.npz")          # default: the original 400 episodes (320 train / 80 calibration)
    ed.LOOK = 20
    X, Y, O = ed.load(Path(data))
    ntr = int(os.environ.get("LEDGE_NTR", 320))
    Xtr = np.concatenate(X[:ntr]); mu, sd = Xtr.mean(0), Xtr.std(0) + 1e-6
    ytr = np.concatenate(Y[:ntr])
    net = ERP.mlp_fit((Xtr - mu) / sd, ytr, pos_w=torch.tensor((1 - ytr.mean()) / max(ytr.mean(), 1e-3)), seed=0, hidden=64)
    sc = [1 / (1 + np.exp(-ERP.pred(net, (f - mu) / sd)[:, 0])) for f in X[ntr:]]
    allneg = np.concatenate([s[y < 0.5] for s, y in zip(sc, Y[ntr:])])
    thr = None
    for q in np.linspace(0.5, 0.9995, 80):
        t = float(np.quantile(allneg, q))
        d_, f_, w_ = ESC.evaluate(sc, O[ntr:], t, 1)
        if f_ <= 0.18:
            thr = t; break
    print(f"ROUTINE detector threshold {thr:.3f} (calibration: about 0.18 false alarms/s; event-level detection {d_:.2f})", flush=True)
    esc = json.loads(Path("data/selfmodel/ledge_escape_by_roll.json").read_text())
    esc_params = [esc[str(r)]["params"] for r in (0, 120, 240)]
    centres = roll_centres()
    return net, mu, sd, thr, centres, esc_params, sc, Y, O


def main() -> None:
    net, mu, sd, thr, centres, esc_params, _sc, _Y, _O = build()
    seeds = list(range(21000, 21100))
    with get_context("spawn").Pool(8, initializer=init_worker, initargs=({k: v for k, v in net.state_dict().items()}, mu, sd, thr, centres, esc_params)) as pool:
        for cond, name in (("none", "no response"), ("oracle", "ORACLE trigger + freeze + escape"), ("detector", "DETECTOR + freeze + escape")):
            res = pool.map(run, [(s, cond) for s in seeds])
            fell = np.mean([r["fell"] for r in res]); tf = [r["t_fall"] for r in res if r["fell"]]
            tot_s = sum(r["seconds"] for r in res)
            print(f"ROUTINE {name:34s} fell {fell:.2f} | median time to fall {np.median(tf) if tf else float('nan'):5.1f} s | triggers {np.mean([r['n_trig'] for r in res]):.2f}/episode, false {np.sum([r['n_false'] for r in res]) / (tot_s / 60):.2f}/min | "
                  f"responding {np.mean([r['resp_frac'] for r in res]) * 100:.0f}% of the time | path {np.mean([r['path'] / r['seconds'] for r in res]) * 100:.1f} cm/s", flush=True)
    print("ROUTINE_DONE", flush=True)


if __name__ == "__main__":
    main()
