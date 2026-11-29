"""Append-only transition log: compressed npz shards of whole episodes with the behaviour-policy id (and log-prob, NaN when the policy has none)."""

from __future__ import annotations

from pathlib import Path

import numpy as np


class TransitionLogger:
    """Collect episodes, write a shard every ``shard_episodes`` episodes into ``<run>/transitions/``."""

    def __init__(self, run: Path, policy_id: str, shard_episodes: int = 100) -> None:
        """Create the shard directory."""
        self.dir = run / "transitions"
        self.dir.mkdir(exist_ok=True)
        self.policy_id, self.shard_episodes = policy_id, shard_episodes
        self._eps: list[dict[str, np.ndarray]] = []
        self._shard = len(list(self.dir.glob("shard_*.npz")))
        self.n_episodes = 0

    def add_episode(self, *, obs: np.ndarray, act: np.ndarray, pose: np.ndarray, contact: np.ndarray, q_true: np.ndarray, head_world: np.ndarray,
                    mode: str, episode_id: int) -> None:
        """Add one episode (arrays are time-major); ``obs[t]`` is the observation AFTER applying ``act[t]``."""
        self._eps.append(dict(obs=obs, act=act, pose=pose, contact=contact, q_true=q_true, head_world=head_world, mode=np.array(mode), episode_id=np.array(episode_id)))
        self.n_episodes += 1
        if len(self._eps) >= self.shard_episodes:
            self.flush()

    def flush(self) -> None:
        """Write the pending episodes as one shard."""
        if not self._eps:
            return
        out = {k: np.stack([e[k] for e in self._eps]) for k in self._eps[0]}
        out["policy_id"] = np.array(self.policy_id)
        out["logprob"] = np.full(out["act"].shape[:2], np.nan, np.float32)
        np.savez_compressed(self.dir / f"shard_{self._shard:04d}.npz", **out)
        self._shard += 1
        self._eps.clear()


def load_shards(run: Path) -> dict[str, np.ndarray]:
    """Concatenate all shards of a run along the episode axis."""
    files = sorted((run / "transitions").glob("shard_*.npz"))
    parts = [np.load(f) for f in files]
    keys = [k for k in parts[0].files if k not in ("policy_id",)]
    return {k: np.concatenate([p[k] for p in parts]) for k in keys}
