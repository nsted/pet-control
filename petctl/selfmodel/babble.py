"""Motor babbling policies (random actuator targets). Modes ``sine`` and ``walk`` are for training; ``holds`` is held out (a different motion type) for evaluation."""

from __future__ import annotations

import numpy as np

MODES = ("sine", "walk", "holds")
TRAIN_MODES = ("sine", "walk")


class Babbler:
    """One babbling episode: ``target(t)`` returns the requested joint targets (rad) at tick ``t``."""

    def __init__(self, mode: str, nj: int, rng: np.random.Generator, hz: float = 20.0, amp_max: float = 2.5) -> None:
        """Draw the episode's random parameters."""
        self.mode, self.nj, self.rng, self.hz = mode, nj, rng, hz
        self.amp_max = amp_max
        self.t = np.zeros(nj)
        if mode == "sine":
            self.amp = rng.uniform(0.2, amp_max, nj)
            self.freq = rng.uniform(0.1, 1.2, nj)
            self.phase = rng.uniform(0, 2 * np.pi, nj)
            self.off = rng.uniform(-0.8, 0.8, nj) * (amp_max - self.amp) / amp_max
        elif mode == "holds":
            self.period = int(rng.integers(20, 60))
            self.pose = rng.uniform(-amp_max, amp_max, nj)

    def target(self, k: int) -> np.ndarray:
        """Requested target for tick ``k``."""
        r = self.rng
        if self.mode == "sine":
            return self.off + self.amp * np.sin(2 * np.pi * self.freq * k / self.hz + self.phase)
        if self.mode == "walk":
            self.t = self.t + r.normal(0.0, 0.25, self.nj) - 0.03 * self.t
            return self.t.copy()
        if k % self.period == 0:
            self.pose = r.uniform(-self.amp_max, self.amp_max, self.nj)
        return self.pose.copy()
