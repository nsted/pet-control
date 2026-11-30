"""Object set and exploration probes (docs/plans/EDGE_AVOIDANCE.md, 'exploration ladder'). Static objects on flat ground; the library gait walks into the object (first contact: the head starts 4.5 cm from the surface and the gait presses in; the library 'forward' gait veers and cannot be trusted to walk a straight 0.4 m), then ONE probe runs from that state.

Objects (random size / orientation per instance): wall (long, thin), wide_block (flat face, 44-60 cm wide), box_small (10-16 cm), pole (r 2-3 cm), cyl_small (r 5-8 cm), cyl_large (r 12-18 cm).
Probes (all feedback or scripted, joint targets at most ~0.35 rad/tick = 7 rad/s):
  touch  hold the current pose 1.5 s (what first contact alone reveals)
  slide  library gait sideways while pressing (0.03 m/s forward, 0.12 m/s lateral), 3.5 s each way: is the surface extended?
  scan   yaw-curl sweep 0 -> +U -> -U -> 0 over 8 s (U = 0.6 rad per joint, all joints the SAME sign = planar curl): error profile vs curl angle
  wrap   yaw-curl toward each side at 0.3 rad/s until resisted (a joint freezes when its tracking error exceeds 0.10 rad for 2 ticks), then back: conform around the object
Recorded per tick (proprioception only): tau, err (target - q), qd, q, up (IMU gravity direction), gyro, probe variable. Privileged (cost / analysis only): modules touching, summed normal force.

    python scripts/selfmodel/probe_sim.py collect --instances 80 --out data/selfmodel/probes.pkl
"""

from __future__ import annotations

import argparse
import math
import os
import pickle
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from obstacle_sim import ObstacleScene  # noqa: E402

CLASSES = ("wall", "wide_block", "box_small", "pole", "cyl_small", "cyl_large")
PROBES = ("touch", "slide", "scan", "wrap")
NJ = 10
SLEW = 0.35                                    # rad per 50 ms tick = 7 rad/s
# curl range per joint: 0.6 / 0.9 (v1, short) or PROBE_RANGE=ext -> 1.2 / 1.4 (the body coils to a radius of gyration of about 8 cm at 1.4 rad per joint, even at the 0.5 N.m cap; self-collision, not torque, is the limit)
EXT = os.environ.get("PROBE_RANGE", "") == "ext"
U_SCAN, WRAP_RATE, WRAP_MAX, ERR_FREEZE = (1.2, 0.3, 1.4, 0.10) if EXT else (0.6, 0.3, 0.9, 0.10)


def make_object(cls: str, rng: np.random.Generator) -> tuple[tuple, tuple, dict]:
    """(obstacles, walls, info) for one instance, object centred at the origin."""
    yaw = float(rng.uniform(0, 2 * math.pi))
    u = lambda a, b: float(rng.uniform(a, b))  # noqa: E731
    if cls == "wall":
        L = u(0.6, 0.9); return (), ((0.0, 0.0, yaw, L),), {"flat": True, "a": L, "b": 0.01, "yaw": yaw}
    if cls == "wide_block":
        a, b = u(0.22, 0.30), u(0.05, 0.09); return (("box", 0.0, 0.0, yaw, a, b),), (), {"flat": True, "a": a, "b": b, "yaw": yaw}
    if cls == "box_small":
        a, b = u(0.05, 0.08), u(0.05, 0.08); return (("box", 0.0, 0.0, yaw, a, b),), (), {"flat": False, "r": max(a, b) * 1.2, "yaw": yaw}
    r = {"pole": u(0.02, 0.03), "cyl_small": u(0.05, 0.08), "cyl_large": u(0.12, 0.18)}[cls]
    return (("cyl", 0.0, 0.0, 0.0, r, r),), (), {"flat": False, "r": r, "yaw": 0.0}


def start_pose(cls: str, info: dict, rng: np.random.Generator) -> tuple[float, float, float]:
    """(x, y, heading) of the head such that walking straight ahead meets the object."""
    psi = math.radians(float(rng.uniform(-20, 20)))                    # SAME approach-angle distribution for every class (v1 used +-25 deg for flat and +-2..8 deg for round objects: the first contact then leaked the class)
    info["psi"] = psi
    if info["flat"]:
        yaw, s = info["yaw"], float(rng.choice([-1.0, 1.0]))
        ex, ey = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
        t = float(rng.uniform(-0.6, 0.6)) * info["a"]
        p = t * ex + s * (info["b"] + 0.10) * ey
        return float(p[0]), float(p[1]), math.atan2(*(-s * ey)[::-1]) + psi
    phi = float(rng.uniform(0, 2 * math.pi))
    p = (info["r"] + 0.10) * np.array([math.cos(phi), math.sin(phi)]) + rng.uniform(-0.015, 0.015, 2)
    return float(p[0]), float(p[1]), phi + math.pi + psi


class ProbeScene(ObstacleScene):
    """One object instance; ``trial`` runs approach + one probe."""

    def _tick(self, rec: dict, tgt: np.ndarray, gait: bool, u: float = 0.0) -> None:
        sim, d, e = self.sim, self.sim.data, self.env
        tau, q, qd = sim.joint_torque().copy(), sim.joint_pos().copy(), sim.joint_vel().copy()
        n_c, mask, cp, U, FN = self.contacts()
        for k, v in (("tau", tau), ("err", tgt - q), ("qd", qd), ("q", q), ("up", d.site_xmat[sim.imu_id].reshape(3, 3)[2, :].copy()), ("gyro", d.sensor("gyro").data.copy()),
                     ("u", u), ("phase", np.array([math.sin(e.cpg.phase), math.cos(e.cpg.phase)]) if gait else np.zeros(2)), ("params", e.cpg.x.copy() if gait else np.zeros(11)),
                     ("n_contact", n_c), ("fn", float(FN.sum()))):
            rec.setdefault(k, []).append(v)

    def approach(self, start: tuple, seed: int) -> bool:
        e, sim, d = self.env, self.sim, self.sim.data
        rng = np.random.default_rng(seed)
        e.reset(seed=seed)
        sim.model.geom_friction[e.floor_geoms, 0] = e.floor_mu0 * float(rng.uniform(0.9, 1.3))
        x, y, hd = start
        sim.reset()                                                           # straight, zero joints (e.reset leaves the previous episode's curled joints, which the settle then straightened INTO the object)
        d.qpos[0], d.qpos[1] = x - 0.095 * math.cos(hd), y - 0.095 * math.sin(hd)       # (x, y) is the HEAD; qpos[0:2] is the root frame 9.5 cm behind it (fixed 2026-11-30; before, the head started 5 cm INSIDE the object)
        d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
        sim.step(np.zeros(self.nj), 0.8)
        if self.contacts()[0] > 0:
            return False                                                  # never start touching or overlapping the object
        e.hist.clear(); e._push()
        cmd = np.array([0.14, 0.0, 0.0])
        e.cmd, e.base = cmd, e.prior(cmd); e.target = e.base.copy()
        for _ in range(int(5.0 / e.dt)):
            e.step(np.zeros(13))
            if self.contacts()[0] >= 1:
                return True
        return False

    def trial(self, probe: str, start: tuple, seed: int, frame_cb=None) -> dict | None:
        """Approach, then run ``probe``; None if the approach never touches the object."""
        if not self.approach(start, seed):
            return None
        e, sim = self.env, self.sim
        rec: dict = {}
        cb = (lambda lab: frame_cb(self, lab)) if frame_cb else (lambda lab: None)

        def direct(target: np.ndarray, cur: np.ndarray, u: float = 0.0) -> np.ndarray:
            cur = cur + np.clip(target - cur, -SLEW, SLEW)
            sim.step(cur, e.dt)
            self._tick(rec, cur, False, u)
            cb(probe)
            return cur
        q0 = sim.joint_pos().copy()
        cur = q0.copy()
        if probe == "touch":
            for _ in range(30):
                cur = direct(q0, cur)
        elif probe == "scan":
            path = np.concatenate([np.linspace(0, U_SCAN, 40), np.linspace(U_SCAN, -U_SCAN, 80), np.linspace(-U_SCAN, 0, 40)])
            for u in path:
                cur = direct(q0 + u, cur, u)
        elif probe == "wrap":
            frozen_final = []
            for side in (+1.0, -1.0):
                tgt, frozen, run = q0.copy(), np.zeros(NJ, bool), np.zeros(NJ, int)
                for i in range(int(WRAP_MAX / WRAP_RATE / e.dt) + 10):
                    err = np.abs(tgt - sim.joint_pos())
                    run = np.where(err > ERR_FREEZE, run + 1, 0)
                    frozen |= run >= 2
                    tgt = np.where(frozen, tgt, np.clip(tgt + side * WRAP_RATE * e.dt, q0 - WRAP_MAX, q0 + WRAP_MAX))
                    cur = direct(tgt, cur, side * float(np.mean(np.abs(tgt - q0))))
                    if frozen.all():
                        break
                frozen_final.append(frozen.copy())
                for _ in range(int(WRAP_MAX / (0.6 * e.dt) / 2) + 4):          # back to the start pose at 0.6 rad/s
                    cur = direct(q0, cur, 0.0)
            rec["frozen"] = np.array(frozen_final)
        elif probe == "slide":
            for lat in (+0.12, -0.12):
                cmd = np.array([0.03, lat, 0.0])
                e.cmd, e.base = cmd, e.prior(cmd); e.target = e.base.copy()
                for _ in range(70):
                    e.step(np.zeros(13))
                    self._tick(rec, e.last_tgt, True, lat)
                    cb(probe)
        else:
            raise KeyError(probe)
        out = {k: np.array(v, dtype=np.float32) if k != "frozen" else v for k, v in rec.items()}
        out.update(probe=probe, duration=len(rec["tau"]) * e.dt, peak_force=float(np.max(rec["fn"])), mean_contact=float(np.mean(np.array(rec["n_contact"]) > 0)))
        return out


def run_instance(job: tuple[str, int, int]) -> list[dict]:
    """One object instance: build once, run every probe from the same start (the approach is deterministic given the seed)."""
    cls, k, base_seed = job
    rng = np.random.default_rng(base_seed)
    obs, walls, info = make_object(cls, rng)
    start = start_pose(cls, info, rng)
    out = []
    try:
        sc = ProbeScene(0, obs=obs, walls=walls)
        for p in PROBES:
            r = sc.trial(p, start, base_seed)
            if r is not None:
                r.update(cls=cls, inst=k, info=info, start=start)
                out.append(r)
    except Exception as ex:  # noqa: BLE001 - one bad instance must not kill the night
        print("instance failed", job, repr(ex), flush=True)
    return out


def collect(out: Path, per_class: int, workers: int) -> None:
    jobs = [(c, k, 100_000 * (ci + 1) + k) for ci, c in enumerate(CLASSES) for k in range(per_class)]
    t0 = time.time()
    with get_context("spawn").Pool(workers) as pool:
        res = pool.map(run_instance, jobs, chunksize=2)
    trials = [t for r in res for t in r]
    with open(out, "wb") as f:
        pickle.dump(trials, f)
    ok = {c: sum(1 for t in trials if t["cls"] == c and t["probe"] == "touch") for c in CLASSES}
    print(f"{len(trials)} trials from {len(jobs)} instances in {time.time() - t0:.0f}s; instances with a first contact per class: {ok}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("collect", "smoke"))
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/probes.pkl"))
    ap.add_argument("--instances", type=int, default=80)
    ap.add_argument("--workers", type=int, default=5)
    a = ap.parse_args()
    if a.mode == "smoke":
        t0 = time.time()
        for c in CLASSES:
            r = run_instance((c, 0, 777 + CLASSES.index(c)))
            print(c, [(t["probe"], f"{t['duration']:.1f}s", f"peak {t['peak_force']:.1f} N", f"contact {t['mean_contact']:.2f}") for t in r])
        print(f"{time.time() - t0:.0f}s")
    else:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        collect(a.out, a.instances, a.workers)
