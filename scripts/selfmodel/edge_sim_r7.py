"""Edge (ledge) scene of scripts/rl/edge_sim.py driven by the RATE-LIMITED gaits (r7_gaits.py): a 1.5 m platform 25 cm high, random-walk commander, per-tick proprioception and overhang labels
in the same format as data/rl/edge/wander_data2.npz, so the existing edge analyses run on it (EDGE_DATA=...).

    python scripts/selfmodel/edge_sim_r7.py collect --episodes 400 --out data/selfmodel/edge_wander_r7.npz
"""

from __future__ import annotations

import argparse
import math
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
from edge_sim import Wander  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402

from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402

DT, H, HALF, NJ, N = 0.05, 0.25, 0.75, 10, 11
KEYS = ("tau", "err", "qd", "up", "gyro", "overhang", "dist_edge", "phase", "params")
_S: dict = {}


def run(seed: int, seconds: float = 60.0) -> dict:
    if "sim" not in _S:
        _S["sim"] = PetSim(BuildParams(n_modules=N, cap_nm=(0.5,) * NJ, dt=0.004, obstacles=(("box", 0.0, 0.0, 0.0, HALF, HALF),), extra={"obstacle_half_h": H / 2}))
        _S["g"] = R7Gaits()
        m = _S["sim"].model
        _S["floor"] = [i for i in range(m.ngeom) if m.geom_bodyid[i] == 0 and m.geom_type[i] == 0]
    sim, g = _S["sim"], _S["g"]
    d = sim.data
    rng = np.random.default_rng(seed)
    sim.reset()
    sim.model.geom_friction[:, 0] = sim.model.geom_friction[:, 0]                    # friction randomised below on the platform geoms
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
    out = {k: [] for k in KEYS}
    prev_tgt, fell = sim.joint_pos().copy(), False
    for i in range(int(seconds / DT)):
        tau, q, qd = sim.joint_torque().copy(), sim.joint_pos().copy(), sim.joint_vel().copy()
        up = d.site_xmat[sim.imu_id].reshape(3, 3)[2, :].copy()
        p = d.xipos[sim.m0_id:sim.m0_id + N]
        outside = (np.abs(p[:, 0]) > HALF) | (np.abs(p[:, 1]) > HALF)
        com = p.mean(axis=0)
        cmd = np.asarray(ctrl.step({"t": i * DT}, {}), float)
        for k, v in (("tau", tau), ("err", prev_tgt - q), ("qd", qd), ("up", up), ("gyro", d.sensor("gyro").data.copy()), ("overhang", int(outside.sum())),
                     ("dist_edge", float(HALF - max(abs(com[0]), abs(com[1])))), ("phase", np.array([math.sin(g.phase), math.cos(g.phase)])), ("params", g.params)):
            out[k].append(v)
        prev_tgt = g.step(cmd)
        sim.step(prev_tgt, DT)
        if d.xipos[sim.m0_id:sim.m0_id + N][:, 2].min() < H - 0.08 or not np.isfinite(d.qpos).all():
            fell = True
            break
    return {**{k: np.array(v) for k, v in out.items()}, "fell": fell}


def collect(out: Path, episodes: int, workers: int) -> None:
    with get_context("spawn").Pool(workers) as pool:
        res = pool.map(run, range(7000, 7000 + episodes), chunksize=4)
    lens = np.array([len(r["overhang"]) for r in res])
    np.savez_compressed(out, lens=lens, fell=np.array([r["fell"] for r in res]), **{k: np.concatenate([r[k] for r in res]) for k in KEYS})
    print(f"{len(res)} episodes, {lens.sum()} ticks, fell {np.mean([r['fell'] for r in res]):.2f}, overhang>0 on {np.mean(np.concatenate([r['overhang'] for r in res]) > 0):.3f} of ticks")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("collect", "smoke"))
    ap.add_argument("--episodes", type=int, default=400)
    ap.add_argument("--workers", type=int, default=5)
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/edge_wander_r7.npz"))
    a = ap.parse_args()
    if a.mode == "smoke":
        r = run(7000, 40.0)
        print("ticks", len(r["overhang"]), "fell", r["fell"], "max overhang", r["overhang"].max(), "mean |err|", float(np.abs(r["err"]).mean()))
    else:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        collect(a.out, a.episodes, a.workers)
