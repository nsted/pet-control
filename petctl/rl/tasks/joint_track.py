"""Body-schema pretraining task (owner idea 2026-11-29): learn what every output controls and how it relates to the proprioceptive inputs, BEFORE locomotion.

Three per-joint modes, mixed per episode: ``position`` (a random target angle that jumps every 2 s), ``velocity`` (the target moves at a constant rate of 0.3-1.5 rad/s for 2 s, then another rate) and ``load`` (position hold
while a random module is pushed by an external force for 1-2 s, so the policy meets torque loads). The observed extra block is the per-joint target (rad) and target rate (rad/s) of the CURRENT segment. Reward = per-tick
tracking cost only (cost-only like S2; nothing here is gated, it is a pretraining stage whose value is measured by warm-starting locomotion).
"""

from __future__ import annotations

from typing import Any

import numpy as np

from petctl.rl.config import EnvConfig
from petctl.rl.tasks.base import Task
from petctl.sim.model_builder import PetSim

SEG_S = 2.0
TRACK_DEAD_RAD, TRACK_SCALE_RAD = 0.02, 0.15
MODES = ("position", "velocity", "load")


class JointTrack(Task):
    """Track per-joint position / velocity targets, with occasional external loads. Never terminates."""

    name = "joint_track"
    score_label = "negative tracking cost"
    terminate_on_flip = False
    extra_obs_dim = 20            # per-joint target angle / pi and target rate / 1.5 rad/s

    @classmethod
    def extra_dim(cls, params: dict[str, float]) -> int:
        """Target block, n = 11 only."""
        return cls.extra_obs_dim

    def __init__(self, cfg: EnvConfig) -> None:
        """No options needed."""
        super().__init__(cfg)
        self.options: dict[str, Any] = {}

    def reset(self, sim: PetSim, rng: np.random.Generator) -> None:
        """Start from the settled pose with a first segment."""
        self.rng = rng
        self.nj = sim.p.n_modules - 1
        self.q0 = sim.joint_pos().copy()
        self.t = 0
        self.mode = "position"
        self._new_segment(sim)

    def _new_segment(self, sim: PetSim) -> None:
        r = self.rng
        self.mode = str(r.choice(MODES))
        self.q_start = self.target.copy() if hasattr(self, "target") else self.q0.copy()
        self.rate = np.zeros(self.nj)
        if self.mode == "position":
            self.goal = np.clip(self.q_start + r.uniform(-0.8, 0.8, self.nj) * (r.random(self.nj) < 0.5), -2.0, 2.0)
        elif self.mode == "velocity":
            self.rate = r.choice([-1.0, 1.0], self.nj) * r.uniform(0.3, 1.5, self.nj) * (r.random(self.nj) < 0.5)
            self.goal = self.q_start.copy()
        else:
            self.goal = self.q_start.copy()
        self.target = self.q_start.copy()
        self.seg_t = 0.0
        self.load = None
        if self.mode == "load":
            body = int(sim.m0_id + r.integers(0, self.nj + 1))
            f = r.normal(size=3)
            self.load = (body, 3.0 * f / np.linalg.norm(f) * r.uniform(0.3, 1.0), float(r.uniform(0.3, 0.8)), float(r.uniform(1.0, 2.0)))   # body, force N, start s, duration s

    def pre_step(self, sim: PetSim, t_s: float) -> None:
        """Advance the target of the current segment; apply the load of the ``load`` mode."""
        d = sim.data
        d.xfrc_applied[:] = 0.0
        if self.load is not None and self.load[2] <= self.seg_t < self.load[2] + self.load[3]:
            d.xfrc_applied[self.load[0], :3] = self.load[1]
        if self.mode == "position":
            self.target = self.q_start + (self.goal - self.q_start) * min(self.seg_t / 0.5, 1.0)          # a 0.5 s ramp to the new angle
        elif self.mode == "velocity":
            self.target = np.clip(self.q_start + self.rate * self.seg_t, -2.5, 2.5)
        self.seg_t += 1.0 / self.cfg.control_hz
        if self.seg_t >= SEG_S:
            self._new_segment(sim)

    def extra_obs(self, sim: PetSim) -> np.ndarray:
        """Per-joint target angle and target rate of the current segment."""
        return np.concatenate([self.target / np.pi, self.rate / 1.5]).astype(np.float32)

    def reward(self, sim: PetSim, action: np.ndarray, prev_action: np.ndarray) -> tuple[float, dict[str, float]]:
        """Tracking cost on the wrapped joint error."""
        e = np.abs((sim.joint_pos() - self.target + np.pi) % (2 * np.pi) - np.pi)
        track = -float(np.mean((np.maximum(e - TRACK_DEAD_RAD, 0.0) / TRACK_SCALE_RAD) ** 2))
        return track, {"track": track}

    def metrics(self, sim: PetSim) -> dict[str, float]:
        """Watchdog task metric: 1 / (1 + mean joint error / 0.1 rad) of the last tick (higher is better)."""
        e = float(np.mean(np.abs(sim.joint_pos() - self.target)))
        return {"distance": 1.0 / (1.0 + e / 0.1), "mean_err_rad": e}
