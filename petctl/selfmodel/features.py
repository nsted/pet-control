"""Featurisation of the raw real-robot channels (no privileged signal can enter) and episode windowing."""

from __future__ import annotations

import numpy as np
import torch

NJ = 10
K = 8                          # history ticks fed to the model (0.4 s at 20 Hz)
TICK_DIM = 2 * NJ + NJ + NJ + 3 + 3 + NJ     # sin q, cos q, qd, tau, gyro, accel, (command - q)
F_DIM = K * TICK_DIM
OBS_DIM = 3 * NJ + 6
TARGET_DIM = OBS_DIM
# scales that bring each channel to O(1)
S_DQ, S_QD, S_TAU, S_GYRO, S_ACC = 0.3, 10.0, 0.5, 10.0, 50.0


def featurize(obs: torch.Tensor, act: torch.Tensor) -> torch.Tensor:
    """(B, K, 36) raw observations and (B, K, 10) applied commands -> (B, K * TICK_DIM). Uses only measured channels and the commands."""
    q, qd, tau, gyro, acc = obs[..., :NJ], obs[..., NJ:2 * NJ], obs[..., 2 * NJ:3 * NJ], obs[..., 3 * NJ:3 * NJ + 3], obs[..., 3 * NJ + 3:]
    x = torch.cat([torch.sin(q), torch.cos(q), qd / S_QD, tau / S_TAU, gyro / S_GYRO, acc / S_ACC, (act - q)], dim=-1).clamp(-6, 6)
    return x.reshape(x.shape[0], -1)


def next_target(obs_t: torch.Tensor, obs_next: torch.Tensor) -> torch.Tensor:
    """Normalised one-step target: delta q, then qd, tau, gyro, accel of the next tick."""
    return torch.cat([(obs_next[:, :NJ] - obs_t[:, :NJ]) / S_DQ, obs_next[:, NJ:2 * NJ] / S_QD, obs_next[:, 2 * NJ:3 * NJ] / S_TAU,
                      obs_next[:, 3 * NJ:3 * NJ + 3] / S_GYRO, obs_next[:, 3 * NJ + 3:] / S_ACC], dim=1)


def target_to_obs(y: torch.Tensor, obs_t: torch.Tensor) -> torch.Tensor:
    """Inverse of ``next_target``."""
    return torch.cat([obs_t[:, :NJ] + y[:, :NJ] * S_DQ, y[:, NJ:2 * NJ] * S_QD, y[:, 2 * NJ:3 * NJ] * S_TAU, y[:, 3 * NJ:3 * NJ + 3] * S_GYRO, y[:, 3 * NJ + 3:] * S_ACC], dim=1)


GROUPS = {"q": slice(0, NJ), "qd": slice(NJ, 2 * NJ), "tau": slice(2 * NJ, 3 * NJ), "gyro": slice(3 * NJ, 3 * NJ + 3), "accel": slice(3 * NJ + 3, OBS_DIM)}


class Windows:
    """All windows of an episode set: window (e, t) = history ticks t-K+1..t, next action act[t+1], next obs obs[t+1], truth pose/contact at t."""

    def __init__(self, d: dict[str, np.ndarray], episodes: np.ndarray) -> None:
        """``d`` = loaded shards; ``episodes`` = indices into the episode axis."""
        self.obs, self.act = d["obs"][episodes], d["act"][episodes]
        self.pose, self.contact = d["pose"][episodes], d["contact"][episodes]
        E, T = self.obs.shape[:2]
        self.E, self.T = E, T
        self.nt = T - K                      # valid t: K-1 .. T-2
        self.n = E * self.nt

    def batch(self, idx: np.ndarray) -> dict[str, torch.Tensor]:
        """Gather windows by flat index."""
        e, t = idx // self.nt, idx % self.nt + K - 1
        ar = t[:, None] + np.arange(-K + 1, 1)[None]
        t_ = lambda a: torch.from_numpy(np.ascontiguousarray(a))  # noqa: E731
        obs_h, act_h = self.obs[e[:, None], ar], self.act[e[:, None], ar]
        return dict(obs_h=t_(obs_h), act_h=t_(act_h), a_next=t_(self.act[e, t + 1]), obs_t=t_(self.obs[e, t]), obs_next=t_(self.obs[e, t + 1]),
                    pose=t_(self.pose[e, t]), contact=t_(self.contact[e, t]), e=e, t=t)
