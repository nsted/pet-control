"""Train the layer-1 self-model on a babbling run, then evaluate (E0 baselines, E1 forward model, E2 shape/contact probe) on in-distribution and held-out motion.

    python scripts/selfmodel/train_ssl.py --data data/selfmodel/runs/<date>_babble1 --name ssl1 [--epochs 12]
Writes a predictor run directory with model.pt, results.json, viz_heldout.npz and manifest.json (depends_on = the data run).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from petctl.selfmodel.features import GROUPS, K, NJ, Windows, featurize, next_target, target_to_obs
from petctl.selfmodel.logger import load_shards
from petctl.selfmodel.metrics import auc, pose_errors
from petctl.selfmodel.models import POSE_DIM, ChainProbe, Probe, SelfModel
from petctl.selfmodel.profiles import load_profile
from petctl.selfmodel.runs import new_run, update_manifest
from petctl.selfmodel.splits import TRAIN_MODES, split_episodes


def iterate(w: Windows, bs: int, rng: np.random.Generator | None):
    """Yield batches (shuffled when ``rng`` is given)."""
    idx = rng.permutation(w.n) if rng is not None else np.arange(w.n)
    for i in range(0, w.n, bs):
        yield w.batch(idx[i:i + bs])


def train_selfmodel(wt: Windows, wv: Windows, epochs: int, seed: int, recon: float = 0.0) -> SelfModel:
    """Next-state prediction (Huber), AdamW + cosine schedule."""
    torch.manual_seed(seed)
    m = SelfModel()
    opt = torch.optim.AdamW(m.parameters(), lr=2e-3, weight_decay=1e-4)
    steps = epochs * (wt.n // 2048 + 1)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=2e-3, total_steps=steps)
    rng = np.random.default_rng(seed)
    for ep in range(epochs):
        m.train()
        tot = 0.0
        for b in iterate(wt, 2048, rng):
            y = next_target(b["obs_t"], b["obs_next"])
            pred, z = m(featurize(b["obs_h"], b["act_h"]), b["a_next"] - b["obs_t"][:, :NJ])
            loss = nn.functional.huber_loss(pred, y)
            if recon > 0:
                q = b["obs_t"][:, :NJ]
                loss = loss + recon * nn.functional.mse_loss(m.rec(z), torch.cat([torch.sin(q), torch.cos(q)], 1))
            opt.zero_grad(); loss.backward(); opt.step(); sched.step()
            tot += float(loss.detach()) * len(y)
        print(f"  selfmodel epoch {ep + 1}/{epochs} train {tot / wt.n:.4f} val {eval_1step(m, wv)['model_huber']:.4f}", flush=True)
    return m


@torch.no_grad()
def eval_1step(m: SelfModel, w: Windows, ridge: torch.Tensor | None = None) -> dict[str, float]:
    """Per-group normalised MSE (1 = predicting the mean of the target) of the model, the no-change baseline and (optionally) ridge, one step ahead."""
    m.eval()
    se = {k: np.zeros(len(range(*s.indices(36)))) for k, s in GROUPS.items()}
    se_nc, se_rg, sy, sy2, n = {}, {}, 0.0, 0.0, 0
    P, N, R, Y = [], [], [], []
    for b in iterate(w, 8192, None):
        y = next_target(b["obs_t"], b["obs_next"])
        f = featurize(b["obs_h"], b["act_h"])
        ar = b["a_next"] - b["obs_t"][:, :NJ]
        pred, _ = m(f, ar)
        P.append(pred); Y.append(y); N.append(next_target(b["obs_t"], b["obs_t"]))
        if ridge is not None:
            R.append(torch.cat([f, ar, torch.ones(len(f), 1)], 1) @ ridge)
    P, Y, N = torch.cat(P), torch.cat(Y), torch.cat(N)
    var = Y.var(0)
    out: dict[str, float] = {"model_huber": float(nn.functional.huber_loss(P, Y))}
    for k, s in GROUPS.items():
        v = float(var[s].mean())
        out[f"{k}_model"] = float(((P - Y)[:, s] ** 2).mean()) / v
        out[f"{k}_nochange"] = float(((N - Y)[:, s] ** 2).mean()) / v
        if R:
            out[f"{k}_ridge"] = float(((torch.cat(R) - Y)[:, s] ** 2).mean()) / v
    return out


@torch.no_grad()
def fit_ridge(wt: Windows, lam: float = 1.0) -> torch.Tensor:
    """Closed-form ridge from (features, a_rel, 1) to the normalised next-state target on the training windows."""
    XtX, Xty = 0.0, 0.0
    for b in iterate(wt, 16384, None):
        y = next_target(b["obs_t"], b["obs_next"])
        x = torch.cat([featurize(b["obs_h"], b["act_h"]), b["a_next"] - b["obs_t"][:, :NJ], torch.ones(len(y), 1)], 1)
        XtX = XtX + x.T @ x; Xty = Xty + x.T @ y
    return torch.linalg.solve(XtX + lam * torch.eye(XtX.shape[0]), Xty)


@torch.no_grad()
def eval_rollout(m: SelfModel, w: Windows, horizons=(1, 5, 20), n_win: int = 1500, seed: int = 0) -> dict[str, dict[str, float]]:
    """Open-loop rollout with the TRUE future commands: RMSE per channel group in physical units, model vs hold-last-observation."""
    m.eval()
    rng = np.random.default_rng(seed)
    H = max(horizons)
    e = rng.integers(0, w.E, n_win)
    t = rng.integers(K - 1, w.T - 1 - H, n_win)
    ar = t[:, None] + np.arange(-K + 1, 1)[None]
    obs_h, act_h = torch.from_numpy(w.obs[e[:, None], ar]), torch.from_numpy(w.act[e[:, None], ar])
    last = obs_h[:, -1].clone()
    res: dict[str, dict[str, float]] = {}
    for h in range(1, H + 1):
        a_next = torch.from_numpy(w.act[e, t + h])
        pred, _ = m(featurize(obs_h, act_h), a_next - obs_h[:, -1, :NJ])
        nxt = target_to_obs(pred, obs_h[:, -1])
        obs_h = torch.cat([obs_h[:, 1:], nxt[:, None]], 1)
        act_h = torch.cat([act_h[:, 1:], a_next[:, None]], 1)
        if h in horizons:
            true = torch.from_numpy(w.obs[e, t + h])
            res[str(h)] = {**{f"{k}_model": float(((nxt - true)[:, s] ** 2).mean().sqrt()) for k, s in GROUPS.items()},
                           **{f"{k}_nochange": float(((last - true)[:, s] ** 2).mean().sqrt()) for k, s in GROUPS.items()}}
    return res


def probe_input(kind: str, m: SelfModel | None, b: dict) -> torch.Tensor:
    """Input of each probe variant."""
    if kind == "ssl_z":
        with torch.no_grad():
            return m.enc(featurize(b["obs_h"], b["act_h"]))
    if kind == "raw_hist":
        return featurize(b["obs_h"], b["act_h"])
    if kind == "chain_q":
        return b["obs_t"][:, :NJ]
    if kind == "q_only":
        q = b["obs_t"][:, :NJ]
        return torch.cat([torch.sin(q), torch.cos(q)], 1)
    raise KeyError(kind)


def train_probe(kind: str, m: SelfModel | None, wt: Windows, epochs: int, seed: int) -> Probe:
    """Train a probe on frozen inputs with privileged labels (labels never reach the self-model)."""
    torch.manual_seed(seed)
    b0 = wt.batch(np.arange(2))
    chain = kind == "chain_q"
    pr = ChainProbe(seed=seed) if chain else Probe(probe_input(kind, m, b0).shape[1])
    lr = 2e-2 if chain else 2e-3
    opt = torch.optim.AdamW(pr.parameters(), lr=lr, weight_decay=0.0 if chain else 1e-4)
    steps = epochs * (wt.n // 2048 + 1)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=lr, total_steps=steps)
    rng = np.random.default_rng(seed)
    pw = torch.tensor(3.0)
    for _ in range(epochs):
        for b in iterate(wt, 2048, rng):
            pose, logit = pr(probe_input(kind, m, b))
            loss = (((pose[..., :3] - b["pose"][..., :3]) / 0.05) ** 2).mean() + ((pose[..., 3:] - b["pose"][..., 3:]) ** 2).mean()
            if not chain:
                loss = loss + nn.functional.binary_cross_entropy_with_logits(logit, b["contact"], pos_weight=pw)
            opt.zero_grad(); loss.backward(); opt.step(); sched.step()
    return pr


@torch.no_grad()
def eval_probe(kind: str, pr: Probe | None, m: SelfModel | None, w: Windows, mean_pose: torch.Tensor | None = None) -> tuple[dict, torch.Tensor]:
    """Position / rotation error and contact AUC of a probe (or the constant mean pose) on ``w``; also returns the predicted poses."""
    P, T, S, C = [], [], [], []
    for b in iterate(w, 8192, None):
        if pr is None:
            pose, logit = mean_pose.expand(len(b["pose"]), -1, -1), torch.zeros(len(b["pose"]), 11)
        else:
            pose, logit = pr(probe_input(kind, m, b))
        P.append(pose); T.append(b["pose"]); S.append(logit); C.append(b["contact"])
    P, T, S, C = torch.cat(P), torch.cat(T), torch.cat(S), torch.cat(C)
    pos, rot = pose_errors(P, T)
    return {"pos_cm_mean": float(pos.mean()), "pos_cm_per_module": pos.round(2).tolist(), "rot_deg_mean": float(rot.mean()),
            "contact_auc": auc(S.numpy().ravel(), C.numpy().ravel()), "contact_rate": float(C.mean())}, P


def main() -> None:
    """CLI entry point."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--name", default="ssl1")
    ap.add_argument("--epochs", type=int, default=12)
    ap.add_argument("--probe-epochs", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--recon", type=float, default=0.0, help="weight of the sin/cos(q) reconstruction auxiliary loss (0 = pure next-state prediction)")
    a = ap.parse_args()
    t0 = time.time()
    data_run = Path(a.data)
    man = json.loads((data_run / "manifest.json").read_text())
    prof = load_profile(man["plant_profile"])
    assert prof.fingerprint() == man["plant_fingerprint"], "data was collected on a different plant fingerprint"
    d = load_shards(data_run)
    modes = d["mode"]
    sp = split_episodes(modes, a.seed)
    tv, ho = np.concatenate([sp["val"], sp["train"]]), sp["heldout"]
    n_val = len(sp["val"])
    wt, wv, wh = Windows(d, sp["train"]), Windows(d, sp["val"]), Windows(d, ho)
    print(f"train {wt.E} eps / val {wv.E} / held-out {wh.E} ({wt.n} train windows)", flush=True)
    run = new_run(a.name, "predictor", prof.name, prof.fingerprint(), a.seed, {"depends_on": [data_run.name], "epochs": a.epochs, "recon_weight": a.recon, "train_modes": list(TRAIN_MODES), "heldout_modes": sorted(set(modes[ho]))})
    m = train_selfmodel(wt, wv, a.epochs, a.seed, a.recon)
    ridge = fit_ridge(wt)
    res: dict = {"E1_onestep": {}, "E1_rollout": {}, "E2_probe": {}}
    for name, w in (("val", wv), ("heldout", wh)):
        res["E1_onestep"][name] = eval_1step(m, w, ridge)
        res["E1_rollout"][name] = eval_rollout(m, w)
    mean_pose = torch.from_numpy(wt.pose.reshape(-1, 11, 9).mean(0))
    probes: dict[str, Probe | None] = {"mean_pose": None}
    for kind in ("ssl_z", "raw_hist", "q_only", "chain_q"):
        print(f"  probe {kind}", flush=True)
        probes[kind] = train_probe(kind, m, wt, a.probe_epochs, a.seed)
    preds_ho: dict[str, torch.Tensor] = {}
    for name, w in (("val", wv), ("heldout", wh)):
        res["E2_probe"][name] = {}
        for kind, pr in probes.items():
            r, P = eval_probe(kind, pr, m, w, mean_pose)
            res["E2_probe"][name][kind] = r
            if name == "heldout":
                preds_ho[kind] = P
    torch.save({"selfmodel": m.state_dict(), "probe_ssl_z": probes["ssl_z"].state_dict(), "chain": probes["chain_q"].state_dict(), "mean_pose": mean_pose}, run / "model.pt")
    # one held-out episode for the viewer (estimates of every variant at every tick), plus its commands and truth
    e0 = 0
    sl = slice(e0 * wh.nt, (e0 + 1) * wh.nt)
    np.savez_compressed(run / "viz_heldout.npz", act=wh.act[e0], truth=wh.pose[e0], head_world=d["head_world"][ho[e0]], contact=wh.contact[e0],
                        **{f"est_{k}": v[sl].numpy() for k, v in preds_ho.items()})
    res["seconds"] = round(time.time() - t0, 1)
    (run / "results.json").write_text(json.dumps(res, indent=2))
    update_manifest(run, results="results.json", dataset_sha=hashlib.sha256(json.dumps(man, sort_keys=True).encode()).hexdigest()[:16],
                    heldout_episode_in_data_run=int(ho[e0]))
    for name in ("val", "heldout"):
        print(f"== {name}: probe position error (cm) / rotation (deg) / contact AUC")
        for kind, r in res["E2_probe"][name].items():
            print(f"   {kind:9s} {r['pos_cm_mean']:6.2f} {r['rot_deg_mean']:6.1f} {r['contact_auc']:.3f}")
        o = res["E1_onestep"][name]
        print(f"== {name}: one-step NMSE (model / ridge / no-change): " + "  ".join(f"{k} {o[k + '_model']:.3f}/{o[k + '_ridge']:.3f}/{o[k + '_nochange']:.3f}" for k in GROUPS))
    print("run", run)


if __name__ == "__main__":
    main()
