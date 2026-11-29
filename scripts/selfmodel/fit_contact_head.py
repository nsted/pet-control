"""Train the contact head (sin/cos of the measured joint angles -> per-module self-contact) for a predictor run and save it as heads.pt next to model.pt.

    python scripts/selfmodel/fit_contact_head.py data/selfmodel/runs/<date>_ssl2
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import torch
from torch import nn

from petctl.selfmodel.features import NJ, Windows
from petctl.selfmodel.logger import load_shards
from petctl.selfmodel.models import Probe
from petctl.selfmodel.runs import RUNS_DIR, update_manifest
from petctl.selfmodel.splits import split_episodes


def main() -> None:
    """Fit on the train split of the run's data run."""
    run = Path(sys.argv[1])
    man = json.loads((run / "manifest.json").read_text())
    data = RUNS_DIR / man["depends_on"][0]
    d = load_shards(data)
    w = Windows(d, split_episodes(d["mode"], man["seed"])["train"])
    torch.manual_seed(0)
    pr = Probe(2 * NJ)
    opt = torch.optim.AdamW(pr.parameters(), lr=2e-3, weight_decay=1e-4)
    rng = np.random.default_rng(0)
    epochs = 20
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=2e-3, total_steps=epochs * (w.n // 2048 + 1))
    for _ in range(epochs):
        idx = rng.permutation(w.n)
        for i in range(0, w.n, 2048):
            b = w.batch(idx[i:i + 2048])
            q = b["obs_t"][:, :NJ]
            _, logit = pr(torch.cat([torch.sin(q), torch.cos(q)], 1))
            loss = nn.functional.binary_cross_entropy_with_logits(logit, b["contact"], pos_weight=torch.tensor(3.0))
            opt.zero_grad(); loss.backward(); opt.step(); sched.step()
    torch.save({"contact_q": pr.state_dict()}, run / "heads.pt")
    update_manifest(run, heads="heads.pt (contact head on sin/cos q)")
    print("saved", run / "heads.pt")


if __name__ == "__main__":
    main()
