"""S3e fallback skill (owner: flipping is not a failure, but the upright gaits need an upright body): get upright from a side / inverted start and stay there. Subclass of ``LocoCmd`` (same observations, start sampling,
homeostasis terms) with a zero command and the reward ``up_dot`` (body-up . world-up, -1 inverted .. +1 upright) per tick, so lying still earns the start value and every degree of righting pays; a policy that begins upright
earns +1 for holding still, which is fine because this skill is only trained from NON-upright starts. Never terminates."""

from __future__ import annotations

from typing import Any

import numpy as np

from petctl.rl.tasks.loco_cmd import LocoCmd
from petctl.sim.model_builder import PetSim


class RightUp(LocoCmd):
    """Self-righting skill."""

    name = "right_up"
    score_label = "mean up_dot"

    def reward(self, sim: PetSim, action: np.ndarray, prev_action: np.ndarray) -> tuple[float, dict[str, float]]:
        """r = up_dot of this tick (the base class still updates the window history and segment logs)."""
        super().reward(sim, action, prev_action)
        up = float(sim.data.site_xmat[sim.imu_id].reshape(3, 3)[2, 2])
        flat = 0.0
        if up >= 0.8:                                                                  # v2: once upright, also be FLAT (joint angles near 0): the locomotion student only starts from a flat straight pose
            q = (sim.joint_pos() + np.pi) % (2 * np.pi) - np.pi
            flat = 1.0 - min(float(np.mean(np.abs(q))) / 0.4, 1.0)
        return up + flat, {"T": up, "stop": 0.0, "flat": flat}

    def metrics(self, sim: PetSim) -> dict[str, float]:
        """Watchdog task metric = the current up_dot (higher is better); plus the base diagnostics."""
        out = super().metrics(sim)
        up = float(sim.data.site_xmat[sim.imu_id].reshape(3, 3)[2, 2])
        out["distance"] = up
        out["up_dot"] = up
        return out
