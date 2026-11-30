"""Commandable locomotion layer built from the CMA-ES gaits found UNDER the 7 rad/s target-rate limit (data/rl/gait_search/r7/): pick the gait whose measured open-loop velocity best matches a
body-velocity command (vx, vy, yaw rate), run it through the CPG (parameter smoothing) and the same per-joint rate limit the search used. Replaces the old library selector (CPGEnv), whose gaits need
10-37 rad/s of target motion and are not deployable.
"""

from __future__ import annotations

import glob
import json
import math
from pathlib import Path

import numpy as np

from petctl.rl.cpg import CPG

OBJECTIVES = ("forward", "reverse", "left", "right", "turn_left", "turn_right", "arc_left", "arc_right")
SIGN = {"arc_left": (1, 0, 1), "arc_right": (1, 0, -1), "forward": (1, 0, 0), "reverse": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0), "turn_left": (0, 0, 1), "turn_right": (0, 0, -1)}
RATE = 7.0
DT = 0.05


class R7Gaits:
    """Gait table + CPG runner."""

    def __init__(self, directory: str | list[str] = "data/rl/gait_search/r7", n_joints: int = 10, smooth_hz: float = 1.0) -> None:
        """``directory``: one folder or a list of folders of search results (best score per objective across all seeds found)."""
        self.table: dict[str, dict] = {}
        dirs = [directory] if isinstance(directory, str) else list(directory)
        for obj in OBJECTIVES:
            best = None
            for f in sorted(g for d_ in dirs for g in glob.glob(f"{d_}/{obj}_n11_s*.json")):
                d = json.load(open(f))
                if best is None or d["score"] > best["score"]:
                    best = d
            if best is not None:
                m = best["metrics"]
                self.table[obj] = {"params": np.array(best["params"], float), "v": np.array([m["vx"], m["vy"], m["yaw_rate"]]), "score": best["score"]}
        if not self.table:
            raise FileNotFoundError(f"no gait search results in {directory}")
        self.nj, self.cpg = n_joints, CPG(n_joints, smooth_hz=smooth_hz)
        self.stand = np.zeros(11)
        self.cpg.reset(self.stand)
        self.prev = np.zeros(n_joints)
        self.current: np.ndarray = self.stand.copy()
        self.name = "stand"

    def reset(self, q: np.ndarray) -> None:
        self.cpg.reset(self.stand)
        self.prev = np.asarray(q, float).copy()
        self.current, self.name = self.stand.copy(), "stand"

    def choose(self, cmd: np.ndarray) -> tuple[str, np.ndarray]:
        """Gait whose measured velocity (vx, vy, yaw x 0.15 m) has the largest positive projection on the command; stand if the command is ~0."""
        c = np.array([cmd[0], cmd[1], cmd[2] * 0.15])
        if np.linalg.norm(c) < 1e-3:
            return "stand", self.stand
        best, bs = "stand", 0.0
        for k, g in self.table.items():
            v = np.array([g["v"][0], g["v"][1], g["v"][2] * 0.15])
            s = float(c @ v) / (np.linalg.norm(c) * (np.linalg.norm(v) + 1e-6)) * min(np.linalg.norm(v) / (np.linalg.norm(c) + 1e-6), 1.0)
            if s > bs:
                best, bs = k, s
        return (best, self.table[best]["params"]) if best != "stand" else ("stand", self.stand)

    def step(self, cmd: np.ndarray) -> np.ndarray:
        """Joint targets for one 50 ms tick (rate-limited)."""
        self.name, self.current = self.choose(cmd)
        tgt = self.cpg.step(DT, self.current)
        step = RATE * DT
        out = self.prev + np.clip(tgt - self.prev, -step, step)
        self.prev = out
        return out

    def step_named(self, name: str) -> np.ndarray:
        """Joint targets for one tick running the named gait ('forward', 'reverse', 'left', 'right', 'turn_left', 'turn_right') or standing (rate-limited)."""
        self.name = name if name in self.table else "stand"
        self.current = self.table[name]["params"] if name in self.table else self.stand
        tgt = self.cpg.step(DT, self.current)
        out = self.prev + np.clip(tgt - self.prev, -RATE * DT, RATE * DT)
        self.prev = out
        return out

    @property
    def phase(self) -> float:
        return float(self.cpg.phase)

    @property
    def params(self) -> np.ndarray:
        return np.array(self.cpg.x, float)
