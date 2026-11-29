"""Floating-body environment for the self-model: raw real-robot observation channels only; privileged truth is returned separately and never enters the model input."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from petctl.rl.config import MIT_TORQUE_Q_NM, MIT_VEL_Q_RAD_S
from petctl.selfmodel.profiles import PlantProfile
from petctl.sim.model_builder import PetSim

OBS_CHANNELS = ("q", "qd", "tau", "gyro", "accel")   # measured joint position / velocity / torque (MIT reply), tail IMU gyro and accelerometer. No world pose, no quaternion.


@dataclass
class Truth:
    """Privileged simulator truth for one tick (display and scoring only)."""

    pose: np.ndarray          # (n_modules, 9): module COM in the head frame (3) + first two columns of the module rotation in the head frame (6)
    contact: np.ndarray       # (n_modules,) 1 when the module touches another module
    q: np.ndarray             # true joint angles
    head_world: np.ndarray    # (7,) head frame position + quaternion in the world (for rendering the estimate over the truth)


class FloatEnv:
    """PET in free space at the profile's control rate. ``step(target)`` applies the slew limit and returns ``(obs, truth)``."""

    def __init__(self, profile: PlantProfile, seed: int = 0) -> None:
        """Build the sim for ``profile``."""
        self.profile = profile
        self.sim = PetSim(profile.build)
        self.n = profile.build.n_modules
        self.nj = self.n - 1
        self.dt = 1.0 / profile.control_hz
        self.rng = np.random.default_rng(seed)
        m = self.sim.model
        self._body_ids = np.array([int(m.body(f"m{k}").id) for k in range(self.n)])
        self._accel = (int(m.sensor("accel").adr[0]), 3)
        self._cmd = np.zeros(self.nj)
        self.obs_dim = 3 * self.nj + 6
        self.noise = profile.noise

    def reset(self, q0: np.ndarray | None = None) -> tuple[np.ndarray, Truth]:
        """Reset to the straight pose (or ``q0``) at rest, zero velocity."""
        self.sim.reset(np.zeros(self.nj) if q0 is None else q0)
        self._cmd = self.sim.joint_pos().copy()
        self.sim.step(self._cmd, self.dt)                      # one tick so the torque / accel channels are populated
        return self._obs(), self._truth()

    def step(self, target: np.ndarray) -> tuple[np.ndarray, np.ndarray, Truth]:
        """Apply ``target`` (rad) through the slew limit; return ``(obs, applied_command, truth)``."""
        req = np.asarray(target, float)
        self._cmd = self._cmd + np.clip(req - self._cmd, -self.profile.slew, self.profile.slew)
        self.sim.step(self._cmd, self.dt)
        return self._obs(), self._cmd.copy(), self._truth()

    def command(self) -> np.ndarray:
        """The last applied (slewed) command."""
        return self._cmd.copy()

    def _obs(self) -> np.ndarray:
        s, d, r = self.sim, self.sim.data, self.rng
        q = s.joint_pos() + r.normal(0.0, self.noise["pos_rad"], self.nj)
        qd = s.joint_vel() + r.normal(0.0, self.noise["vel_rad_s"], self.nj)
        qd = np.round(qd / MIT_VEL_Q_RAD_S) * MIT_VEL_Q_RAD_S
        tau = np.round(s.joint_torque() / MIT_TORQUE_Q_NM) * MIT_TORQUE_Q_NM
        a0, n = self._accel
        return np.concatenate([q, qd, tau, s.sensor("gyro"), d.sensordata[a0:a0 + n]]).astype(np.float32)

    def _truth(self) -> Truth:
        m, d = self.sim.model, self.sim.data
        ids = self._body_ids
        R0 = d.xmat[ids[0]].reshape(3, 3)
        p = (d.xipos[ids] - d.xipos[ids[0]]) @ R0                       # R0^T (p_k - p_0), row-vector form
        Rk = np.einsum("ji,kjl->kil", R0, d.xmat[ids].reshape(-1, 3, 3))  # R0^T R_k
        pose = np.concatenate([p, Rk[:, :, 0], Rk[:, :, 1]], axis=1)       # columns 1 and 2 of R, column-first (decoders read [col1, col2])
        contact = np.zeros(self.n)
        body_to_mod = {int(b): i for i, b in enumerate(ids)}
        for c in d.contact[:d.ncon]:
            for g in (c.geom1, c.geom2):
                i = body_to_mod.get(int(m.geom_bodyid[g]))
                if i is not None:
                    contact[i] = 1.0
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, d.xmat[ids[0]])
        return Truth(pose.astype(np.float32), contact.astype(np.float32), self.sim.joint_pos().copy().astype(np.float32),
                     np.concatenate([d.xipos[ids[0]], quat]).astype(np.float32))
