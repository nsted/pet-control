"""Rung 3/4 alternative search: learn the joint ORDER by gradient descent with a soft permutation (Sinkhorn) that hardens over training, jointly with the chain geometry.

The model is told nothing about which joint sits where: chain position i reads sum_j P[i, j] * (measured joint j), P = Sinkhorn(logits / tau), tau annealed from 1 to ~0.03.
Truth is used only to REPORT how many positions are right.

    python scripts/selfmodel/learn_order_soft.py --data data/selfmodel/runs/<date>_babble3 --seed 0
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
from scipy.optimize import linear_sum_assignment

from petctl.selfmodel.features import S_GYRO
from petctl.selfmodel.ident import FloatingChain
from petctl.selfmodel.logger import load_shards
from petctl.selfmodel.runs import new_run, update_manifest
from petctl.selfmodel.splits import split_episodes

NJ = 10


def sinkhorn(logits: torch.Tensor, tau: float, iters: int = 25) -> torch.Tensor:
    """Doubly-stochastic matrix from logits (log-domain Sinkhorn)."""
    x = logits / tau
    for _ in range(iters):
        x = x - torch.logsumexp(x, dim=1, keepdim=True)
        x = x - torch.logsumexp(x, dim=0, keepdim=True)
    return torch.exp(x)


def flat(d, eps):
    o = torch.from_numpy(d["obs"][eps][:, 3:].reshape(-1, 36))
    return o[:, :10], o[:, 10:20], o[:, 30:33]


@torch.no_grad()
def nmse(m, q, qd, g, perm=None, P=None, n=20000):
    i = torch.arange(0, len(q), max(1, len(q) // n))
    if perm is not None:
        qq, qdd = q[i][:, perm], qd[i][:, perm]
    else:
        qq, qdd = q[i] @ P.T, qd[i] @ P.T
    return float(((m.gyro(qq, qdd) - g[i]) ** 2).sum() / (g[i] ** 2).sum())


def main() -> None:
    """Run one seed."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--steps", type=int, default=4000); ap.add_argument("--tau0", type=float, default=1.0); ap.add_argument("--tau1", type=float, default=0.03)
    ap.add_argument("--batch", type=int, default=4096); ap.add_argument("--name", default=None)
    a = ap.parse_args()
    t0 = time.time()
    torch.manual_seed(a.seed)
    data_run = Path(a.data)
    man = json.loads((data_run / "manifest.json").read_text())
    d = load_shards(data_run)
    sp = split_episodes(d["mode"], 0)
    qt, qdt, gt = flat(d, sp["train"])
    qv, qdv, gv = flat(d, sp["val"])
    run = new_run(a.name or f"soft_order{a.seed}", "structure_search", man["plant_profile"], man["plant_fingerprint"], a.seed, {"depends_on": [data_run.name], "method": "soft permutation (Sinkhorn)", "steps": a.steps})
    m = FloatingChain(seed=a.seed)
    logits = torch.nn.Parameter(0.1 * torch.randn(NJ, NJ))
    opt = torch.optim.Adam([{"params": m.parameters(), "lr": 2e-2}, {"params": [logits], "lr": 8e-2}])
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.steps)
    hist = []
    for step in range(a.steps + 1):
        tau = a.tau0 * (a.tau1 / a.tau0) ** (step / a.steps)
        if step % 200 == 0:
            with torch.no_grad():
                P = sinkhorn(logits, tau)
                r, c = linear_sum_assignment(-P.numpy())
                perm = [int(x) for x in c[np.argsort(r)]]
            hist.append({"step": step, "tau": tau, "soft_val_nmse": nmse(m, qv, qdv, gv, P=P), "hard_perm": perm, "positions_correct": int(sum(p == i for i, p in enumerate(perm)))})
            print(f"[soft{a.seed}] step {step:5d} tau {tau:.3f} soft val NMSE {hist[-1]['soft_val_nmse']:.3f} hard-perm positions right {hist[-1]['positions_correct']}/10 ({time.time() - t0:.0f}s)", flush=True)
        if step == a.steps:
            break
        i = torch.randint(0, len(qt), (a.batch,))
        P = sinkhorn(logits, tau)
        loss = torch.nn.functional.huber_loss(m.gyro(qt[i] @ P.T, qdt[i] @ P.T) / S_GYRO, gt[i] / S_GYRO)
        opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(m.parameters(), 5.0); opt.step(); sched.step()
    perm = hist[-1]["hard_perm"]
    opt2 = torch.optim.Adam(m.parameters(), lr=1e-2)           # fine-tune the geometry under the hard order
    for _ in range(800):
        i = torch.randint(0, len(qt), (a.batch,))
        loss = torch.nn.functional.huber_loss(m.gyro(qt[i][:, perm], qdt[i][:, perm]) / S_GYRO, gt[i] / S_GYRO)
        opt2.zero_grad(); loss.backward(); opt2.step()
    final = nmse(m, qv, qdv, gv, perm=perm)
    out = {"seed": a.seed, "hard_perm": perm, "positions_correct": int(sum(p == i for i, p in enumerate(perm))), "val_gyro_nmse_hard_order_after_finetune": final, "history": hist, "seconds": round(time.time() - t0, 1)}
    (run / "results.json").write_text(json.dumps(out, indent=2))
    update_manifest(run, results="results.json", final_nmse=final, positions_correct=out["positions_correct"])
    print(f"[soft{a.seed}] FINAL hard order {perm} positions right {out['positions_correct']}/10, val gyro NMSE {final:.4f} (correct order gets ~0.001)")


if __name__ == "__main__":
    main()
