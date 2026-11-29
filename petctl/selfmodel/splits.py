"""Episode splits shared by training and evaluation: train / val on the babbling modes, held-out on a different motion type."""

from __future__ import annotations

import numpy as np

TRAIN_MODES = ("sine", "walk")


def split_episodes(modes: np.ndarray, seed: int = 0) -> dict[str, np.ndarray]:
    """``{"train", "val", "heldout"}`` episode indices (val = 15 % of the train-mode episodes, shuffled with ``seed``; held-out = every other mode)."""
    tv = np.where(np.isin(modes, TRAIN_MODES))[0]
    np.random.default_rng(seed).shuffle(tv)
    n_val = max(1, int(0.15 * len(tv)))
    return {"train": tv[n_val:], "val": tv[:n_val], "heldout": np.where(~np.isin(modes, TRAIN_MODES))[0]}
