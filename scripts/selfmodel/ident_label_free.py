"""Label-free body identification: fit a free-floating chain (geometry + module inertia) so that, with total angular momentum = 0, it predicts the measured tail gyro from the
measured joint angles and rates. NO pose labels are used for fitting or restart selection; truth enters only in the scoring (similarity alignment + gauge-free axis angles).

    python scripts/selfmodel/ident_label_free.py --data data/selfmodel/runs/<date>_babble3 --name ident1
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch

from petctl.selfmodel.features import S_GYRO
from petctl.selfmodel.ident import FloatingChain, similarity_align
from petctl.selfmodel.logger import load_shards
from petctl.selfmodel.metrics import pose_errors
from petctl.selfmodel.profiles import load_profile
from petctl.selfmodel.runs import new_run, update_manifest
from petctl.selfmodel.splits import split_episodes

SKIP = 3


def flat(d: dict, eps: np.ndarray) -> dict[str, torch.Tensor]:
    """Per-tick arrays of the chosen episodes: measured q, qd, gyro (fitting inputs) and truth pose (scoring only)."""
    o = torch.from_numpy(d["obs"][eps][:, SKIP:].reshape(-1, 36))
    return {"q": o[:, :10], "qd": o[:, 10:20], "gyro": o[:, 30:33], "pose": torch.from_numpy(d["pose"][eps][:, SKIP:].reshape(-1, 11, 9))}


@torch.no_grad()
def gyro_nmse(m: FloatingChain, s: dict[str, torch.Tensor], n: int = 40000) -> float:
    """Fraction of the gyro energy not explained (0 = perfect, 1 = predicting zero)."""
    i = torch.arange(0, len(s["q"]), max(1, len(s["q"]) // n))
    g = m.gyro(s["q"][i], s["qd"][i])
    return float(((g - s["gyro"][i]) ** 2).sum() / (s["gyro"][i] ** 2).sum())


def true_axes(profile_name: str) -> np.ndarray:
    """Truth joint axes at q = 0 (common frame) from the sim (scoring only)."""
    from petctl.selfmodel.env import FloatEnv
    env = FloatEnv(load_profile(profile_name), 0)
    m = env.sim.model
    return np.array([m.jnt_axis[int(m.joint(f"j{k}").id)] for k in range(1, 11)])


def axis_angle_error(est: np.ndarray, true: np.ndarray) -> tuple[float, np.ndarray]:
    """Mean absolute difference (deg) of all pairwise joint-axis angles (gauge-free: invariant to head-frame orientation and mirroring)."""
    def pair(a):
        a = a / np.linalg.norm(a, axis=1, keepdims=True)
        return np.degrees(np.arccos(np.clip(a @ a.T, -1, 1)))
    iu = np.triu_indices(10, 1)
    e = np.abs(pair(est) - pair(true))[iu]
    return float(e.mean()), pair(est)


def score(m: FloatingChain, val: dict, held: dict, profile_name: str) -> dict:
    """Truth-based scoring: similarity-align estimated to true head-frame positions (fit on val), then position error on val and held-out motion."""
    with torch.no_grad():
        iv = torch.arange(0, len(val["q"]), max(1, len(val["q"]) // 20000))
        pv = m.chain.kinematics(val["q"][iv])["p"]
        _, G, s = similarity_align(pv, val["pose"][iv][..., :3])
        out = {"scale": s, "reflection": bool(torch.det(G) < 0)}
        for name, st in (("val", val), ("heldout", held)):
            ii = torch.arange(0, len(st["q"]), max(1, len(st["q"]) // 20000))
            p = s * (m.chain.kinematics(st["q"][ii])["p"] @ G.T)
            pos = (p - st["pose"][ii][..., :3]).norm(dim=-1).mean(0) * 100
            out[name] = {"pos_cm_mean": float(pos.mean()), "pos_cm_per_module": pos.numpy().round(2).tolist()}
        a_est = m.chain.kinematics(torch.zeros(1, 10))["a"][0].numpy()
    err, _ = axis_angle_error(a_est, true_axes(profile_name))
    out["axis_pair_angle_err_deg"] = err
    out["inertia"] = torch.exp(m.log_inertia).detach().numpy().tolist()
    return out


def main() -> None:
    """CLI entry point."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--name", default="ident1")
    ap.add_argument("--restarts", type=int, default=4)
    ap.add_argument("--steps", type=int, default=3000)
    ap.add_argument("--batch", type=int, default=4096)
    ap.add_argument("--lr", type=float, default=2e-2)
    ap.add_argument("--snap-every", type=int, default=150)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--perm", default="", help="scramble the joint order the model is told: 'swap:i,j' or 'rand:SEED' (structure-identifiability test)")
    a = ap.parse_args()
    t0 = time.time()
    data_run = Path(a.data)
    man = json.loads((data_run / "manifest.json").read_text())
    prof = load_profile(man["plant_profile"])
    assert prof.fingerprint() == man["plant_fingerprint"], "plant fingerprint mismatch"
    d = load_shards(data_run)
    sp = split_episodes(d["mode"], a.seed)
    tr, va, ho = flat(d, sp["train"]), flat(d, sp["val"]), flat(d, sp["heldout"])
    perm = list(range(10))
    if a.perm.startswith("swap:"):
        i, j = (int(x) for x in a.perm[5:].split(","))
        perm[i], perm[j] = perm[j], perm[i]
    elif a.perm.startswith("rand:"):
        perm = [int(x) for x in np.random.default_rng(int(a.perm[5:])).permutation(10)]
    if a.perm:
        for st in (tr, va, ho):
            st["q"], st["qd"] = st["q"][:, perm], st["qd"][:, perm]
    run = new_run(a.name, "identification", prof.name, prof.fingerprint(), a.seed, {"depends_on": [data_run.name], "method": "label-free: L=0 floating chain -> tail gyro", "restarts": a.restarts, "steps": a.steps, "joint_order_told_to_model": perm})
    results, best, best_nmse, best_snaps = [], None, 9e9, None
    for r in range(a.restarts):
        torch.manual_seed(a.seed * 100 + r)
        m = FloatingChain(seed=a.seed * 100 + r)
        opt = torch.optim.Adam(m.parameters(), lr=a.lr)
        sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.steps)
        snaps, hist = [], []
        for step in range(a.steps + 1):
            if step % a.snap_every == 0:
                snaps.append({k: v.detach().clone().numpy() for k, v in m.state_dict().items()})
                hist.append((step, gyro_nmse(m, va)))
                print(f"  restart {r} step {step:5d} val gyro NMSE {hist[-1][1]:.4f}  ({time.time() - t0:.0f}s)", flush=True)
            if step == a.steps:
                break
            i = torch.randint(0, len(tr["q"]), (a.batch,))
            loss = torch.nn.functional.huber_loss(m.gyro(tr["q"][i], tr["qd"][i]) / S_GYRO, tr["gyro"][i] / S_GYRO)
            opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(m.parameters(), 5.0); opt.step(); sched.step()
        nmse = gyro_nmse(m, va)
        results.append({"restart": r, "val_gyro_nmse": nmse, "heldout_gyro_nmse": gyro_nmse(m, ho), "history": hist})
        if nmse < best_nmse:
            best, best_nmse, best_snaps = m, nmse, snaps
    sc = score(best, va, ho, prof.name)           # truth used only here
    sel = int(np.argmin([x["val_gyro_nmse"] for x in results]))
    out = {"selected_restart": sel, "restarts": results, "score_vs_truth": sc, "seconds": round(time.time() - t0, 1)}
    (run / "results.json").write_text(json.dumps(out, indent=2))
    torch.save({"state": best.state_dict()}, run / "model.pt")
    np.savez_compressed(run / "snapshots.npz", **{f"s{i}_{k}": v for i, s in enumerate(best_snaps) for k, v in s.items()}, n=len(best_snaps), snap_every=a.snap_every)
    update_manifest(run, results="results.json")
    print("restarts val gyro NMSE:", [round(x["val_gyro_nmse"], 4) for x in results], "selected", sel)
    print(f"score vs truth (similarity-aligned): val {sc['val']['pos_cm_mean']:.2f} cm, heldout {sc['heldout']['pos_cm_mean']:.2f} cm, scale {sc['scale']:.3f}, reflection {sc['reflection']}, axis-pair angle err {sc['axis_pair_angle_err_deg']:.1f} deg")
    print("run", run)


if __name__ == "__main__":
    main()
