"""Shape and contact metrics (privileged truth is used here for scoring only)."""

from __future__ import annotations

import numpy as np
import torch


def rot_from_6d(r6: torch.Tensor) -> torch.Tensor:
    """(..., 6) first-two-columns encoding -> (..., 3, 3) rotation matrices by Gram-Schmidt."""
    a = r6[..., :3] / (r6[..., :3].norm(dim=-1, keepdim=True) + 1e-9)
    b = r6[..., 3:6] - (a * r6[..., 3:6]).sum(-1, keepdim=True) * a
    b = b / (b.norm(dim=-1, keepdim=True) + 1e-9)
    return torch.stack([a, b, torch.cross(a, b, dim=-1)], dim=-1)


def pose_errors(pred: torch.Tensor, true: torch.Tensor) -> tuple[np.ndarray, np.ndarray]:
    """Per-module mean position error (cm) and rotation error (deg) over samples; ``pred``/``true`` are (N, 11, 9)."""
    pos = (pred[..., :3] - true[..., :3]).norm(dim=-1).mean(0) * 100
    Rp, Rt = rot_from_6d(pred[..., 3:9]), rot_from_6d(true[..., 3:9])
    tr = (Rp.transpose(-1, -2) @ Rt).diagonal(dim1=-2, dim2=-1).sum(-1)
    ang = torch.rad2deg(torch.acos(((tr - 1) / 2).clamp(-1, 1))).mean(0)
    return pos.numpy(), ang.numpy()


def auc(score: np.ndarray, label: np.ndarray) -> float:
    """Rank-based ROC AUC (nan when one class is absent)."""
    pos, neg = score[label > 0.5], score[label <= 0.5]
    if len(pos) == 0 or len(neg) == 0:
        return float("nan")
    r = np.argsort(np.argsort(np.concatenate([pos, neg]))) + 1
    return float((r[:len(pos)].sum() - len(pos) * (len(pos) + 1) / 2) / (len(pos) * len(neg)))
