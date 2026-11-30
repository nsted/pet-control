"""Label-free identification of the body from proprioception: a free-floating chain with zero total angular momentum predicts the tail IMU gyro.

Free space, starting at rest, no external wrench => total angular momentum L = 0 about the centre of mass. Given the joint angles q and rates qd and a candidate body (the fitted
kinematic chain plus module inertia), L = 0 fixes the head's angular velocity w_h = Theta^-1 rhs (the falling-cat effect), hence the tail's angular velocity, hence the gyro
reading in the tail frame. Fitting the body so the predicted gyro matches the measured one needs NO pose labels. Gauges that the gyro cannot see: the orientation of the head
frame, chirality (mirror image), and the overall length scale (it cancels in w_h); scoring therefore aligns by a similarity transform and also reports gauge-free axis angles.
"""

from __future__ import annotations

import torch
from torch import nn

from petctl.selfmodel.models import ChainProbe


class FloatingChain(nn.Module):
    """Chain kinematics (``ChainProbe``) + one shared diagonal module inertia (identical modules, unit mass) -> predicted tail gyro."""

    def __init__(self, seed: int = 0, nj: int = 10) -> None:
        """Random small initial geometry; inertia starts at a box-like isotropic value."""
        super().__init__()
        self.chain = ChainProbe(nj, seed)
        self.log_inertia = nn.Parameter(torch.full((3,), -6.0))       # per unit mass (m = 1), module frame; scale-coupled to the lengths (see module docstring)
        self.nj = nj

    def gyro(self, q: torch.Tensor, qd: torch.Tensor) -> torch.Tensor:
        """Predicted tail gyro (B, 3) in the tail frame from measured joint angles and rates."""
        k = self.chain.kinematics(q)
        p, R, a, o = k["p"], k["R"], k["a"], k["o"]
        n1 = p.shape[1]
        mask = torch.tril(torch.ones(n1, self.nj), diagonal=-1).T.T            # mask[k, j] = 1 when joint j (0-based) moves module k (k >= j + 1)
        mask = torch.stack([(torch.arange(self.nj) < kk).float() for kk in range(n1)])        # (n1, nj)
        qdm = qd[:, None, :, None] * mask[None, :, :, None]                    # (B, n1, nj, 1)
        w_rel = (a[:, None] * qdm).sum(2)                                     # module angular velocity relative to the head frame (B, n1, 3)
        lever = p[:, :, None, :] - o[:, None, :, :]                           # (B, n1, nj, 3)
        v_rel = (torch.cross(a[:, None].expand_as(lever), lever, dim=-1) * qdm).sum(2)    # module COM velocity relative to the head frame
        c = p.mean(1, keepdim=True)
        r = p - c
        vc = v_rel.mean(1, keepdim=True)
        I = torch.exp(self.log_inertia)
        Ik = R @ torch.diag_embed(I).expand(1, 1, 3, 3) @ R.transpose(-1, -2)     # (B, n1, 3, 3) module inertia in the head frame
        eye = torch.eye(3)
        theta = (Ik + (r.pow(2).sum(-1)[..., None, None] * eye - r[..., :, None] * r[..., None, :])).sum(1)
        rhs = -((Ik @ w_rel[..., None])[..., 0] + torch.cross(r, v_rel - vc, dim=-1)).sum(1)
        w_h = torch.linalg.solve(theta + 1e-9 * eye, rhs[..., None])[..., 0]
        w_tail = w_h + w_rel[:, -1]
        return (R[:, -1].transpose(-1, -2) @ w_tail[..., None])[..., 0]


def similarity_align(est: torch.Tensor, true: torch.Tensor, allow_reflection: bool = True) -> tuple[torch.Tensor, torch.Tensor, float]:
    """Best global map x -> s * G x (G orthogonal) from estimated to true head-frame positions, pooled over samples; returns (aligned est, G, s)."""
    X, Y = est.reshape(-1, 3), true.reshape(-1, 3)
    H = X.T @ Y
    U, S, Vh = torch.linalg.svd(H)
    G = Vh.T @ U.T
    if not allow_reflection and torch.det(G) < 0:
        Vh = Vh.clone(); Vh[-1] *= -1
        G = Vh.T @ U.T
    s = float(((X @ G.T) * Y).sum() / (X * X).sum())
    return s * (est @ G.T), G, s
