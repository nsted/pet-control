"""Self-model networks: a history encoder trained by next-state prediction (self-supervised), and probes that read grounded outputs from a frozen encoder."""

from __future__ import annotations

import torch
from torch import nn

from petctl.selfmodel.features import F_DIM, NJ, TARGET_DIM

Z_DIM = 128
POSE_DIM = 11 * 9


def mlp(i: int, h: int, o: int, layers: int = 2) -> nn.Sequential:
    """Plain MLP with GELU."""
    mods: list[nn.Module] = []
    d = i
    for _ in range(layers):
        mods += [nn.Linear(d, h), nn.GELU()]
        d = h
    mods.append(nn.Linear(d, o))
    return nn.Sequential(*mods)


class SelfModel(nn.Module):
    """History -> latent z; (z, next command - q) -> next proprioception (normalised delta q, qd, tau, gyro, accel)."""

    def __init__(self) -> None:
        """Build encoder and forward head."""
        super().__init__()
        self.enc = nn.Sequential(mlp(F_DIM, 256, Z_DIM, 2), nn.GELU())
        self.fwd = mlp(Z_DIM + NJ, 256, TARGET_DIM, 2)
        self.rec = mlp(Z_DIM, 128, 2 * NJ, 1)       # optional auxiliary head (--recon): reconstruct sin q, cos q of the latest tick, so z must keep the configuration

    def forward(self, feats: torch.Tensor, a_rel: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Return ``(next-state prediction, z)``."""
        z = self.enc(feats)
        return self.fwd(torch.cat([z, a_rel], dim=1)), z


class Probe(nn.Module):
    """Grounded readout: input vector -> module poses (head frame, 11 x 9) and per-module self-contact logits."""

    def __init__(self, d_in: int) -> None:
        """Build the probe MLP."""
        super().__init__()
        self.net = mlp(d_in, 256, POSE_DIM + 11, 2)

    def forward(self, x: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Return ``(pose (B, 11, 9) in metres / unit rotation columns, contact logits (B, 11))``."""
        o = self.net(x)
        pose = o[:, :POSE_DIM].reshape(-1, 11, 9)
        pose = torch.cat([pose[..., :3] * 0.1, pose[..., 3:]], dim=-1)
        return pose, o[:, POSE_DIM:]


def _rodrigues(axis: torch.Tensor, q: torch.Tensor) -> torch.Tensor:
    """Rotation about unit ``axis`` (3,) by angles ``q`` (B,) -> (B, 3, 3)."""
    a = axis / (axis.norm() + 1e-9)
    K = torch.zeros(3, 3)
    K = torch.stack([torch.stack([torch.zeros(()), -a[2], a[1]]), torch.stack([a[2], torch.zeros(()), -a[0]]), torch.stack([-a[1], a[0], torch.zeros(())])])
    s, c = torch.sin(q)[:, None, None], torch.cos(q)[:, None, None]
    return torch.eye(3) + s * K + (1 - c) * (K @ K)


class ChainProbe(nn.Module):
    """Structured body model: a serial chain of ``n`` single-axis joints with unknown fixed transforms (15 numbers per joint) fitted to poses.

    Module frame M_k = (COM_k, body orientation). Joint frame F_k = M_{k-1} * (R0_k, t_k); M_k = F_k * Rot(axis_k, q_k) * (I, c_k). The head M_0 is the identity (head frame).
    """

    def __init__(self, n_joints: int = NJ, seed: int = 0) -> None:
        """Random small initial parameters."""
        super().__init__()
        g = torch.Generator().manual_seed(seed)
        self.r0 = nn.Parameter(torch.eye(3)[:2].reshape(1, 6).repeat(n_joints, 1).T.reshape(6, n_joints).T.clone() if False else torch.cat([torch.tensor([1.0, 0, 0, 0, 1.0, 0])[None].repeat(n_joints, 1)], 0) + 0.05 * torch.randn(n_joints, 6, generator=g))
        self.t = nn.Parameter(0.02 * torch.randn(n_joints, 3, generator=g))
        self.axis = nn.Parameter(torch.randn(n_joints, 3, generator=g))
        self.c = nn.Parameter(0.02 * torch.randn(n_joints, 3, generator=g))
        self.nj = n_joints

    def forward(self, q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """``q`` (B, n_joints) -> ``(pose (B, n+1, 9), zero contact logits)``."""
        k = self.kinematics(q)
        return torch.cat([k["p"], k["R"][..., :, 0], k["R"][..., :, 1]], dim=-1), torch.zeros(q.shape[0], self.nj + 1)

    def kinematics(self, q: torch.Tensor) -> dict[str, torch.Tensor]:
        """Full chain kinematics in the head frame: module COM positions ``p`` (B, n+1, 3), orientations ``R`` (B, n+1, 3, 3), joint axes ``a`` (B, n, 3) and joint origins ``o`` (B, n, 3)."""
        from petctl.selfmodel.metrics import rot_from_6d
        B = q.shape[0]
        ps, Rs, As, Os = [torch.zeros(B, 3)], [torch.eye(3).expand(B, 3, 3)], [], []
        R, p = Rs[0], ps[0]
        R0 = rot_from_6d(self.r0)
        for k in range(self.nj):
            Rf = R @ R0[k]
            pf = p + (R @ self.t[k][:, None])[:, :, 0]
            As.append((Rf @ (self.axis[k] / (self.axis[k].norm() + 1e-9))[:, None])[:, :, 0])
            Os.append(pf)
            Rm = Rf @ _rodrigues(self.axis[k], q[:, k])
            p = pf + (Rm @ self.c[k][:, None])[:, :, 0]
            R = Rm
            ps.append(p); Rs.append(R)
        return {"p": torch.stack(ps, 1), "R": torch.stack(Rs, 1), "a": torch.stack(As, 1), "o": torch.stack(Os, 1)}

    def _forward_old(self, q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        from petctl.selfmodel.metrics import rot_from_6d
        B = q.shape[0]
        R = torch.eye(3).expand(B, 3, 3)
        p = torch.zeros(B, 3)
        poses = [torch.cat([p, R[:, :, 0], R[:, :, 1]], 1)]
        R0 = rot_from_6d(self.r0)
        for k in range(self.nj):
            Rf = R @ R0[k]
            pf = p + (R @ self.t[k][:, None])[:, :, 0]
            Rm = Rf @ _rodrigues(self.axis[k], q[:, k])
            pm = pf + (Rm @ self.c[k][:, None])[:, :, 0]
            R, p = Rm, pm
            poses.append(torch.cat([p, R[:, :, 0], R[:, :, 1]], 1))
        return torch.stack(poses, 1), torch.zeros(B, self.nj + 1)
