"""Predictor interface (foundation contract v1) and the layer-1 self-model as a Predictor.

A Predictor reads a short history of RAW real-robot channels (obs (B, K, 36), applied commands (B, K, 10)) and returns grounded outputs. ``features()`` is what RL layers
consume: fixed dimension, documented fields, version number, body frame only. Latents are never exposed (separately trained networks have unrelated latents).
"""

from __future__ import annotations

from pathlib import Path
from typing import Protocol

import numpy as np
import torch

from petctl.selfmodel.features import NJ, featurize
from petctl.selfmodel.models import ChainProbe, Probe, SelfModel

FEATURE_SPEC = {"version": 1, "dim": 110, "groups": {"kinematic_body_frame": {"slice": [0, 110], "gravity_independent": True,
                "fields": "pose (11 modules x [COM xyz in head frame (m), rotation columns 1-2 in head frame]) then contact probability (11)"}}}


class Predictor(Protocol):
    """What the evaluator and RL layers may rely on."""

    def predict(self, obs_hist: np.ndarray, act_hist: np.ndarray) -> dict[str, np.ndarray]:
        """Grounded outputs: ``pose`` (B, 11, 9), ``contact_prob`` (B, 11)."""

    def features(self, obs_hist: np.ndarray, act_hist: np.ndarray) -> np.ndarray:
        """Fixed-size grounded feature vector (B, FEATURE_SPEC['dim'])."""


class MeanPosePredictor:
    """Baseline: ignores the input and returns a constant mean body shape and the base contact rate."""

    def __init__(self, mean_pose: np.ndarray, contact_rate: float = 0.0) -> None:
        """Store the constants."""
        self.mean_pose, self.contact_rate = mean_pose.astype(np.float32), contact_rate

    def predict(self, obs_hist: np.ndarray, act_hist: np.ndarray) -> dict[str, np.ndarray]:
        """Constant outputs."""
        b = len(obs_hist)
        return {"pose": np.broadcast_to(self.mean_pose, (b, 11, 9)).copy(), "contact_prob": np.full((b, 11), self.contact_rate, np.float32)}

    def features(self, obs_hist: np.ndarray, act_hist: np.ndarray) -> np.ndarray:
        """Flattened constant outputs."""
        p = self.predict(obs_hist, act_hist)
        return np.concatenate([p["pose"].reshape(len(obs_hist), -1), p["contact_prob"]], axis=1)


class SelfModelPredictor:
    """The trained layer-1 self-model read from a predictor run directory.

    Grounded outputs: module poses from the fitted kinematic chain (``chain`` in model.pt) driven by the measured joint angles, contact probability from the contact head
    (``heads.pt``, written by scripts/selfmodel/fit_contact_head.py) when present. The self-supervised forward model gives ``next_target`` (a plant-dependent output that is
    NOT part of ``features``). ``pose_source="ssl_z"`` switches the pose to the probe on the SSL latent (the 'does the latent hold shape' test).
    """

    def __init__(self, run: Path, pose_source: str = "chain") -> None:
        """Load ``model.pt`` (and ``heads.pt`` if it exists) of ``run``."""
        ck = torch.load(run / "model.pt", map_location="cpu")
        self.model = SelfModel()
        self.model.load_state_dict(ck["selfmodel"], strict=False)
        self.probe = Probe(128)
        self.probe.load_state_dict(ck["probe_ssl_z"])
        self.chain = ChainProbe()
        self.chain.load_state_dict(ck["chain"])
        self.contact = None
        if (run / "heads.pt").exists():
            self.contact = Probe(2 * NJ)
            self.contact.load_state_dict(torch.load(run / "heads.pt", map_location="cpu")["contact_q"])
            self.contact.eval()
        for m in (self.model, self.probe, self.chain):
            m.eval()
        self.run, self.pose_source = run, pose_source

    @torch.no_grad()
    def predict(self, obs_hist: np.ndarray, act_hist: np.ndarray, a_next: np.ndarray | None = None) -> dict[str, np.ndarray]:
        """Pose (B, 11, 9), contact probability (B, 11) and, when ``a_next`` is given, the predicted next proprioception (plant-dependent, not in ``features``)."""
        o, a = torch.from_numpy(np.asarray(obs_hist, np.float32)), torch.from_numpy(np.asarray(act_hist, np.float32))
        q = o[:, -1, :NJ]
        if self.pose_source == "ssl_z":
            pose, logit = self.probe(self.model.enc(featurize(o, a)))
        else:
            pose, _ = self.chain(q)
            logit = self.contact(torch.cat([torch.sin(q), torch.cos(q)], 1))[1] if self.contact is not None else torch.zeros(len(q), 11)
        out = {"pose": pose.numpy(), "contact_prob": torch.sigmoid(logit).numpy()}
        if a_next is not None:
            y, _ = self.model(featurize(o, a), torch.from_numpy(np.asarray(a_next, np.float32)) - q)
            out["next_target"] = y.numpy()
        return out

    def features(self, obs_hist: np.ndarray, act_hist: np.ndarray) -> np.ndarray:
        """The grounded, gravity-independent feature vector (FEATURE_SPEC)."""
        p = self.predict(obs_hist, act_hist)
        return np.concatenate([p["pose"].reshape(len(p["pose"]), -1), p["contact_prob"]], axis=1)
