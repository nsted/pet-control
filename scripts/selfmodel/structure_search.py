"""Rung 4 (Bongard-style estimation-exploration): discover WHICH JOINT SITS WHERE in the chain, plus the geometry, with the joint order NOT given.

A population of candidate bodies (a joint order + fitted geometry, each a free-floating chain predicting the tail gyro under L = 0) competes. Each round the robot (1) picks the next
movement, either where the candidates disagree most about the gyro ('active') or at random ('random'), (2) runs it in the sim, (3) refits every candidate on all data so far and tries
swap mutations of its joint order. Truth is used only to REPORT how many chain positions hold the right joint. Still assumed: hinge joints, serial chain, IMU on the tail, the physics.

    python scripts/selfmodel/structure_search.py --arm active --seed 0 --name ss_active0
"""

from __future__ import annotations

import argparse
import copy
import json
import time

import numpy as np
import torch

from petctl.selfmodel.babble import MODES, Babbler
from petctl.selfmodel.env import FloatEnv
from petctl.selfmodel.features import S_GYRO
from petctl.selfmodel.ident import FloatingChain
from petctl.selfmodel.profiles import load_profile
from petctl.selfmodel.runs import new_run, update_manifest

NJ = 10


def run_segment(env: FloatEnv, mode: str, rng: np.random.Generator, ticks: int, amp: float) -> dict[str, np.ndarray]:
    """Execute one babbling segment from the straight pose; return measured q, qd, gyro per tick."""
    b = Babbler(mode, NJ, rng, env.profile.control_hz, amp_max=amp)
    env.reset()
    rows = [env.step(b.target(k))[0] for k in range(ticks)]
    o = np.array(rows)[2:]
    return {"q": o[:, :10], "qd": o[:, 10:20], "gyro": o[:, 30:33]}


def imagined_segment(mode: str, rng: np.random.Generator, ticks: int, amp: float, slew: float, hz: float) -> tuple[np.ndarray, np.ndarray]:
    """What the robot expects a commanded segment to look like (joint angles = slew-limited command, rates by differencing): used only to pick experiments."""
    b = Babbler(mode, NJ, rng, hz, amp_max=amp)
    cmd, qs = np.zeros(NJ), []
    for k in range(ticks):
        cmd = cmd + np.clip(b.target(k) - cmd, -slew, slew)
        qs.append(cmd.copy())
    q = np.array(qs)
    return q[2:], np.gradient(q, axis=0)[2:] * hz


class Cand:
    """One hypothesis: joint order + fitted chain geometry."""

    def __init__(self, perm: list[int], seed: int) -> None:
        self.perm, self.m = perm, FloatingChain(seed)

    def gyro(self, q, qd):
        return self.m.gyro(q[:, self.perm], qd[:, self.perm])


def fit(c: Cand, D: dict[str, torch.Tensor], steps: int, lr: float, rng: np.random.Generator, batch: int = 2048) -> None:
    """Gradient refit of the geometry on all data so far (warm start)."""
    opt = torch.optim.Adam(c.m.parameters(), lr=lr)
    n = len(D["q"])
    for _ in range(steps):
        i = torch.from_numpy(rng.integers(0, n, min(batch, n)))
        loss = torch.nn.functional.huber_loss(c.gyro(D["q"][i], D["qd"][i]) / S_GYRO, D["gyro"][i] / S_GYRO)
        opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(c.m.parameters(), 5.0); opt.step()


@torch.no_grad()
def nmse(c: Cand, D: dict[str, torch.Tensor], n: int = 6000) -> float:
    """Unexplained gyro energy fraction on (a subsample of) D."""
    i = torch.arange(0, len(D["q"]), max(1, len(D["q"]) // n))
    return float(((c.gyro(D["q"][i], D["qd"][i]) - D["gyro"][i]) ** 2).sum() / (D["gyro"][i] ** 2).sum())


def cat(parts: list[dict[str, np.ndarray]]) -> dict[str, torch.Tensor]:
    return {k: torch.from_numpy(np.concatenate([p[k] for p in parts]).astype(np.float32)) for k in ("q", "qd", "gyro")}


def main() -> None:
    """Run one arm."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", choices=("active", "random"), required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--name", default=None)
    ap.add_argument("--rounds", type=int, default=12)
    ap.add_argument("--pop", type=int, default=6)
    ap.add_argument("--ticks", type=int, default=160)
    ap.add_argument("--n-cand", type=int, default=24)
    a = ap.parse_args()
    t0 = time.time()
    prof = load_profile("float_v2")
    env = FloatEnv(prof, a.seed)
    rng = np.random.default_rng(1000 + a.seed)             # same experiments pool for both arms at a given seed
    rng_fit = np.random.default_rng(a.seed)
    torch.manual_seed(a.seed)
    run = new_run(a.name or f"ss_{a.arm}{a.seed}", "structure_search", prof.name, prof.fingerprint(), a.seed, {"arm": a.arm, "rounds": a.rounds, "pop": a.pop})
    parts = [run_segment(env, MODES[i % 3], rng, a.ticks, 2.5) for i in range(3)]            # same 3 starting experiments in both arms
    D = cat(parts)
    pop = [Cand([int(x) for x in rng_fit.permutation(NJ)], a.seed * 100 + i) for i in range(a.pop)]
    for c in pop:
        fit(c, D, 250, 2e-2, rng_fit)
    log = []
    sel_rng = np.random.default_rng(77 + a.seed)
    for rnd in range(a.rounds + 1):
        errs = [nmse(c, D) for c in pop]
        b = int(np.argmin(errs))
        correct = int(sum(p == i for i, p in enumerate(pop[b].perm)))
        log.append({"round": rnd, "ticks": int(len(D["q"])), "best_nmse": errs[b], "mean_nmse": float(np.mean(errs)), "best_perm": pop[b].perm, "positions_correct": correct,
                    "all_nmse": errs, "all_perms": [c.perm for c in pop], "seconds": round(time.time() - t0, 1)})
        print(f"[{a.arm}{a.seed}] round {rnd:2d} ticks {log[-1]['ticks']:5d} best gyro NMSE {errs[b]:.4f} (mean {np.mean(errs):.3f}) correct positions {correct}/10 perm {pop[b].perm} ({time.time() - t0:.0f}s)", flush=True)
        if rnd == a.rounds:
            break
        # ---- exploration: pick the next movement
        cands = []
        for _ in range(a.n_cand):
            mode, amp = MODES[int(sel_rng.integers(0, 3))], float(sel_rng.uniform(0.8, 2.8))
            cands.append((mode, amp, int(sel_rng.integers(0, 2 ** 31))))
        if a.arm == "active":
            scores = []
            for mode, amp, sd in cands:
                q, qd = imagined_segment(mode, np.random.default_rng(sd), a.ticks, amp, prof.slew, prof.control_hz)
                qt, qdt = torch.from_numpy(q.astype(np.float32)), torch.from_numpy(qd.astype(np.float32))
                with torch.no_grad():
                    g = torch.stack([c.gyro(qt, qdt) for c in pop])            # (K, T, 3)
                scores.append(float(g.std(0).mean()))
            pick = int(np.argmax(scores))
        else:
            pick = int(sel_rng.integers(0, a.n_cand))
        mode, amp, sd = cands[pick]
        parts.append(run_segment(env, mode, np.random.default_rng(sd), a.ticks, amp))
        D = cat(parts)
        # ---- estimation: refit, then swap mutations
        for c in pop:
            fit(c, D, 100, 1e-2, rng_fit)
            cur = nmse(c, D)
            for _ in range(2):
                i, j = (int(x) for x in rng_fit.choice(NJ, 2, replace=False))
                nc = copy.deepcopy(c)
                nc.perm[i], nc.perm[j] = nc.perm[j], nc.perm[i]
                fit(nc, D, 120, 1.5e-2, rng_fit)
                e = nmse(nc, D)
                if e < cur:
                    c.perm, c.m, cur = nc.perm, nc.m, e
    (run / "results.json").write_text(json.dumps({"arm": a.arm, "seed": a.seed, "log": log}, indent=2))
    update_manifest(run, results="results.json", final_best_nmse=log[-1]["best_nmse"], final_positions_correct=log[-1]["positions_correct"], seconds=round(time.time() - t0, 1))
    print("run", run)


if __name__ == "__main__":
    main()
