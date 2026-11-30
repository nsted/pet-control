"""Obstacle scene (docs/plans/EDGE_AVOIDANCE.md, 'suspect -> confirm -> respond' built on obstacles first): a walled arena on flat ground with scattered boxes, cylinders and inner walls,
the robust-library selector as the locomotion layer (as in scripts/rl/edge_sim.py), a random-walk commander, and per-tick contact labels (obstacle / wall vs floor vs self) used ONLY for scoring.

    python scripts/selfmodel/obstacle_sim.py collect --out data/selfmodel/obstacle_wander.npz --layouts 24 --episodes-per-layout 12
Per-tick recorded proprioception (what the robot has): tau, err (joint tracking error), qd, up (IMU gravity direction), gyro, phase, params. Labels (privileged): n_contact (modules touching an
obstacle or wall), mask (which modules), cpos (mean obstacle contact point in the head frame), dist_obs (distance of the head COM to the nearest obstacle surface, approximate).
"""

from __future__ import annotations

import argparse
import math
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
from edge_sim import Wander  # noqa: E402

from petctl.rl.cpg_env import CPGEnv  # noqa: E402
from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402

CAP = 0.5
DATA_DEFAULT = Path("data/selfmodel/obstacle_wander.npz")
HALF = 1.2                                    # arena half size (m)
N = 11
KEYS = ("tau", "err", "qd", "up", "gyro", "phase", "params", "n_contact", "mask", "cpos", "dist_obs", "mod_u", "mod_fn", "head_R")


def layout(seed: int) -> tuple[tuple, tuple, list]:
    """(obstacles, walls, circles for clearance checks): 4 boundary walls, 5-8 boxes / cylinders, 1-3 inner walls."""
    r = np.random.default_rng(10_000 + seed)
    walls = [(0.0, HALF, 0.0, HALF), (0.0, -HALF, 0.0, HALF), (HALF, 0.0, math.pi / 2, HALF), (-HALF, 0.0, math.pi / 2, HALF)]
    circles = []
    for _ in range(int(r.integers(1, 4))):
        cx, cy, yaw, hl = r.uniform(-0.7, 0.7), r.uniform(-0.7, 0.7), r.uniform(0, math.pi), r.uniform(0.25, 0.55)
        walls.append((cx, cy, yaw, hl)); circles.append((cx, cy, hl + 0.05))
    obs = []
    for _ in range(int(r.integers(5, 9))):
        kind = str(r.choice(["box", "cyl", "ell"]))
        x, y, yaw, a, b = r.uniform(-0.9, 0.9), r.uniform(-0.9, 0.9), r.uniform(0, math.pi), r.uniform(0.06, 0.2), r.uniform(0.06, 0.2)
        obs.append((kind, x, y, yaw, a, b)); circles.append((x, y, max(a, b)))
    return tuple(obs), tuple(walls), circles


class ObstacleScene:
    """One arena layout; ``run`` plays one wander episode and records per-tick arrays."""

    def __init__(self, layout_seed: int = 0, obs: tuple | None = None, walls: tuple | None = None) -> None:
        self.nj = N - 1
        self.obs, self.walls, self.circles = layout(layout_seed) if obs is None else (tuple(obs), tuple(walls or ()), [])
        self.env = CPGEnv(n_modules=N, randomise=False, use_prior=True, scale_f=True, episode_s=1e4, cmd_s=1e6, mask_s=0.0)
        self.sim = PetSim(BuildParams(n_modules=N, cap_nm=(CAP,) * self.nj, dt=0.004, obstacles=self.obs, walls=self.walls))
        e, m = self.env, self.sim.model
        e.sim = self.sim
        e.floor_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_type[g] == 0]
        e.floor_mu0 = m.geom_friction[e.floor_geoms, 0].copy()
        e.kp0, e.kd0 = (g.copy() for g in self.sim.gains())
        e.last_tgt = np.zeros(self.nj)
        orig = e.cpg.step

        def stepper(dt, tgt):
            e.last_tgt = orig(dt, tgt)
            return e.last_tgt
        e.cpg.step = stepper
        self.mod_of_geom = {}
        self.static = set()
        for g in range(m.ngeom):
            nm = m.geom(g).name
            if nm.startswith("g") and nm[1:].isdigit():
                self.mod_of_geom[g] = int(nm[1:])
            elif nm.startswith(("obs", "wall")):
                self.static.add(g)

    def clear(self, x: float, y: float, margin: float = 0.35) -> bool:
        return abs(x) < HALF - 0.3 and abs(y) < HALF - 0.3 and all(math.hypot(x - cx, y - cy) > rr + margin for cx, cy, rr in self.circles)

    def contacts(self) -> tuple[int, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """(# modules touching an obstacle / wall, boolean mask, mean contact point in the head frame, per-module force-weighted unit vector pointing from the module TOWARD the obstacle (world frame, zeros when
        free), per-module summed normal force (N))."""
        import mujoco
        d, m = self.sim.data, self.sim.model
        mask = np.zeros(N, bool); pts = []
        U, FN = np.zeros((N, 3)), np.zeros(N)
        f6 = np.zeros(6)
        for i, c in enumerate(d.contact[:d.ncon]):
            a, b = int(c.geom1), int(c.geom2)
            if a in self.static and b in self.mod_of_geom:
                mod, sign = self.mod_of_geom[b], -1.0                  # frame normal points geom1 -> geom2 = obstacle -> module; we want module -> obstacle
            elif b in self.static and a in self.mod_of_geom:
                mod, sign = self.mod_of_geom[a], 1.0
            else:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            fn = max(float(f6[0]), 0.0)
            mask[mod] = True; pts.append(c.pos.copy())
            U[mod] += (fn + 1e-6) * sign * np.asarray(c.frame[:3]); FN[mod] += fn
        nz = mask
        U[nz] /= np.linalg.norm(U[nz], axis=1, keepdims=True) + 1e-9
        if pts:
            R = d.xmat[self.sim.m0_id].reshape(3, 3)
            cp = R.T @ (np.mean(pts, axis=0) - d.xipos[self.sim.m0_id])
        else:
            cp = np.zeros(3)
        return int(mask.sum()), mask, cp, U, FN

    def run(self, seed: int, seconds: float = 40.0, frame_cb=None) -> dict[str, np.ndarray]:
        e, sim, d = self.env, self.sim, self.sim.data
        rng = np.random.default_rng(seed)
        e.reset(seed=seed)
        mu = float(rng.uniform(0.9, 1.3))
        sim.model.geom_friction[e.floor_geoms, 0] = e.floor_mu0 * mu
        for _ in range(200):
            x, y = rng.uniform(-HALF + 0.3, HALF - 0.3, 2)
            if self.clear(x, y):
                break
        yaw = rng.uniform(-math.pi, math.pi)
        d.qpos[0], d.qpos[1] = x, y
        d.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        sim.step(np.zeros(self.nj), 0.8)
        e.hist.clear(); e._push()
        ctrl = Wander(); ctrl.reset(rng)
        out = {k: [] for k in KEYS}
        cmd_prev = None
        for i in range(int(seconds / e.dt)):
            tau, q, qd = sim.joint_torque().copy(), sim.joint_pos().copy(), sim.joint_vel().copy()
            up = d.site_xmat[sim.imu_id].reshape(3, 3)[2, :].copy()
            cmd = np.asarray(ctrl.step({"t": i * e.dt}, {}), float)
            if cmd_prev is None or not np.allclose(cmd, cmd_prev):
                e.cmd, e.base = cmd, e.prior(cmd)
                e.target = e.base.copy()
                cmd_prev = cmd.copy()
            n_c, mask, cp, mod_u, mod_fn = self.contacts()
            head = d.xipos[sim.m0_id][:2]
            dist = min([abs(math.hypot(head[0] - o[1], head[1] - o[2]) - max(o[4], o[5])) for o in self.obs] + [HALF - max(abs(head[0]), abs(head[1]))])
            for k, v in (("tau", tau), ("err", e.last_tgt - q), ("qd", qd), ("up", up), ("gyro", d.sensor("gyro").data.copy()), ("phase", np.array([math.sin(e.cpg.phase), math.cos(e.cpg.phase)])),
                         ("params", e.cpg.x.copy()), ("n_contact", n_c), ("mask", mask), ("cpos", cp), ("dist_obs", dist), ("mod_u", mod_u), ("mod_fn", mod_fn), ("head_R", d.xmat[sim.m0_id].copy())):
                out[k].append(v)
            if frame_cb is not None:
                frame_cb(self, i)
            _o, _r, term, _tr, _inf = e.step(np.zeros(13))
            if sim.data.xipos[sim.m0_id][2] < -0.1 or not np.isfinite(sim.data.qpos).all():
                break
        return {k: np.array(v) for k, v in out.items()}


_CACHE: dict = {}


def work(job: tuple[int, int]) -> dict:
    lay, seed = job
    if lay not in _CACHE:
        _CACHE.clear()
        _CACHE[lay] = ObstacleScene(lay)
    return _CACHE[lay].run(seed)


def collect(out: Path, layouts: int, per: int, workers: int) -> None:
    jobs = [(l, 1000 * l + s) for l in range(layouts) for s in range(per)]
    with get_context("spawn").Pool(workers) as pool:
        res = pool.map(work, jobs, chunksize=per)
    lens = np.array([len(r["n_contact"]) for r in res])
    np.savez_compressed(out, lens=lens, layout=np.repeat(np.arange(layouts), per), **{k: np.concatenate([r[k] for r in res]) for k in KEYS})
    nc = np.concatenate([r["n_contact"] for r in res])
    print(f"{len(res)} episodes, {lens.sum()} ticks, obstacle contact on {np.mean(nc > 0):.3f} of ticks, median modules in contact when touching {np.median(nc[nc > 0]):.0f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("collect", "smoke"))
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/obstacle_wander.npz"))
    ap.add_argument("--layouts", type=int, default=24)
    ap.add_argument("--episodes-per-layout", type=int, default=12)
    ap.add_argument("--workers", type=int, default=9)
    a = ap.parse_args()
    if a.mode == "smoke":
        import time
        t0 = time.time()
        sc = ObstacleScene(0)
        r = sc.run(1, 20.0)
        nc = r["n_contact"]
        print(f"build+20 s episode: {time.time() - t0:.1f} s wall; ticks {len(nc)}; contact ticks {np.mean(nc > 0):.3f}; max modules in contact {nc.max()}; |err| mean {np.abs(r['err']).mean():.3f}")
        print("obstacles:", len(sc.obs), "walls:", len(sc.walls))
    else:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        collect(a.out, a.layouts, a.episodes_per_layout, a.workers)
