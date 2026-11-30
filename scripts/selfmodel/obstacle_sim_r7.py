"""Obstacle arena (obstacle_sim.py layouts, labels and recorded arrays) driven by the RATE-LIMITED gaits (r7_gaits.py) instead of the old library selector.

    python scripts/selfmodel/obstacle_sim_r7.py collect --out data/selfmodel/obstacle_wander_r7.npz --layouts 40 --episodes-per-layout 12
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
from obstacle_sim import CAP, HALF, KEYS, N, ObstacleScene, layout  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402

from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402

DT = 0.05


class ObstacleSceneR7(ObstacleScene):
    def __init__(self, layout_seed: int = 0, obs: tuple | None = None, walls: tuple | None = None) -> None:
        self.nj = N - 1
        self.obs, self.walls, self.circles = layout(layout_seed) if obs is None else (tuple(obs), tuple(walls or ()), [])
        self.sim = PetSim(BuildParams(n_modules=N, cap_nm=(CAP,) * self.nj, dt=0.004, obstacles=self.obs, walls=self.walls))
        m = self.sim.model
        self.floor_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_type[g] == 0]
        self.floor_mu0 = m.geom_friction[self.floor_geoms, 0].copy()
        self.mod_of_geom, self.static = {}, set()
        for g in range(m.ngeom):
            nm = m.geom(g).name
            if nm.startswith("g") and nm[1:].isdigit():
                self.mod_of_geom[g] = int(nm[1:])
            elif nm.startswith(("obs", "wall")):
                self.static.add(g)
        self.gaits = R7Gaits()

    def run(self, seed: int, seconds: float = 40.0, frame_cb=None) -> dict[str, np.ndarray]:
        sim, d, g = self.sim, self.sim.data, self.gaits
        rng = np.random.default_rng(seed)
        sim.reset()
        sim.model.geom_friction[self.floor_geoms, 0] = self.floor_mu0 * float(rng.uniform(0.9, 1.3))
        for _ in range(200):
            x, y = rng.uniform(-HALF + 0.3, HALF - 0.3, 2)
            if self.clear(x, y):
                break
        yaw = rng.uniform(-math.pi, math.pi)
        d.qpos[0], d.qpos[1] = x, y
        d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        sim.step(np.zeros(self.nj), 0.8)
        g.reset(sim.joint_pos())
        ctrl = Wander(); ctrl.reset(rng)
        out = {k: [] for k in KEYS}
        prev_tgt = sim.joint_pos().copy()
        for i in range(int(seconds / DT)):
            tau, q, qd = sim.joint_torque().copy(), sim.joint_pos().copy(), sim.joint_vel().copy()
            up = d.site_xmat[sim.imu_id].reshape(3, 3)[2, :].copy()
            cmd = np.asarray(ctrl.step({"t": i * DT}, {}), float)
            n_c, mask, cp, mod_u, mod_fn = self.contacts()
            head = d.xipos[sim.m0_id][:2]
            dist = min([abs(math.hypot(head[0] - o[1], head[1] - o[2]) - max(o[4], o[5])) for o in self.obs] + [HALF - max(abs(head[0]), abs(head[1]))])
            for k, v in (("tau", tau), ("err", prev_tgt - q), ("qd", qd), ("up", up), ("gyro", d.sensor("gyro").data.copy()), ("phase", np.array([math.sin(g.phase), math.cos(g.phase)])),
                         ("params", g.params), ("n_contact", n_c), ("mask", mask), ("cpos", cp), ("dist_obs", dist), ("mod_u", mod_u), ("mod_fn", mod_fn), ("head_R", d.xmat[sim.m0_id].copy())):
                out[k].append(v)
            if frame_cb is not None:
                frame_cb(self, i)
            prev_tgt = g.step(cmd)
            sim.step(prev_tgt, DT)
            if not np.isfinite(d.qpos).all() or d.xipos[sim.m0_id][2] < -0.1:
                break
        return {k: np.array(v) for k, v in out.items()}


_CACHE: dict = {}


def work(job: tuple[int, int]) -> dict:
    lay, seed = job
    if lay not in _CACHE:
        _CACHE.clear()
        _CACHE[lay] = ObstacleSceneR7(lay)
    return _CACHE[lay].run(seed)


def collect(out: Path, layouts: int, per: int, workers: int) -> None:
    jobs = [(l, 1000 * l + s) for l in range(layouts) for s in range(per)]
    with get_context("spawn").Pool(workers) as pool:
        res = pool.map(work, jobs, chunksize=per)
    lens = np.array([len(r["n_contact"]) for r in res])
    np.savez_compressed(out, lens=lens, layout=np.repeat(np.arange(layouts), per), **{k: np.concatenate([r[k] for r in res]) for k in KEYS})
    nc = np.concatenate([r["n_contact"] for r in res])
    cen = np.array([np.linalg.norm(r["cpos"], axis=1).mean() for r in res])
    print(f"{len(res)} episodes, {lens.sum()} ticks, obstacle contact on {np.mean(nc > 0):.3f} of ticks, median modules touching {np.median(nc[nc > 0]):.0f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("collect", "smoke"))
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/obstacle_wander_r7.npz"))
    ap.add_argument("--layouts", type=int, default=40)
    ap.add_argument("--episodes-per-layout", type=int, default=12)
    ap.add_argument("--workers", type=int, default=5)
    a = ap.parse_args()
    if a.mode == "smoke":
        sc = ObstacleSceneR7(0)
        print("gaits available:", {k: (np.round(v["v"][:2] * 100, 1).tolist(), round(v["score"], 3)) for k, v in sc.gaits.table.items()})
        r = sc.run(1, 20.0)
        h = r["head_R"].reshape(-1, 3, 3)[:, :, 0]
        print(f"20 s: ticks {len(r['n_contact'])}, contact {np.mean(r['n_contact'] > 0):.3f}, mean |err| {np.abs(r['err']).mean():.3f}")
    else:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        collect(a.out, a.layouts, a.episodes_per_layout, a.workers)
