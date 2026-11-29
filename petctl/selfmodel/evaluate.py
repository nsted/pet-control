"""One evaluator for any Predictor: ``evaluate(predictor, data_run, suite)`` scores shape (cm, deg) and contact (AUC) on a split of a transition-log run."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import torch

from petctl.selfmodel.features import Windows
from petctl.selfmodel.logger import load_shards
from petctl.selfmodel.metrics import auc, pose_errors
from petctl.selfmodel.predictor import Predictor
from petctl.selfmodel.splits import split_episodes


def evaluate(predictor: Predictor, data_run: Path, suite: str = "heldout", seed: int = 0, batch: int = 8192) -> dict[str, float]:
    """Score ``predictor`` on ``suite`` in {"train", "val", "heldout"} of ``data_run``. Same windows as scripts/selfmodel/train_ssl.py, same metrics."""
    d = load_shards(data_run)
    w = Windows(d, split_episodes(d["mode"], seed)[suite])
    P, T, S, C = [], [], [], []
    for i in range(0, w.n, batch):
        b = w.batch(np.arange(i, min(i + batch, w.n)))
        out = predictor.predict(b["obs_h"].numpy(), b["act_h"].numpy())
        P.append(torch.from_numpy(out["pose"])); T.append(b["pose"]); S.append(out["contact_prob"]); C.append(b["contact"].numpy())
    P, T, S, C = torch.cat(P), torch.cat(T), np.concatenate(S), np.concatenate(C)
    pos, rot = pose_errors(P, T)
    return {"pos_cm_mean": float(pos.mean()), "rot_deg_mean": float(rot.mean()), "contact_auc": auc(S.ravel(), C.ravel()), "n_windows": float(w.n)}
