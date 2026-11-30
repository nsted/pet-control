"""Rescue and fall rates of the searched escape gait and r7 turn_right vs the time the gait runs (4 / 8 / 12 s), same 160 fresh placements (ESCAPE_SECONDS read by ledge_escape_search).

    ESCAPE_SECONDS=8 python scripts/selfmodel/ledge_escape_time.py
"""

from __future__ import annotations

import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_escape_search as L  # noqa: E402


def main() -> None:
    res = json.loads(Path("data/selfmodel/ledge_escape.json").read_text())
    with get_context("spawn").Pool(8) as pool:
        for name, pp in (("searched escape gait", list(res["best_params"])), ("r7 turn_right", list(L.R7.table["turn_right"]["params"]))):
            out = [r for r in pool.map(L.episode, [(pp, 50_000 + 11 * i + 3) for i in range(160)]) if r.get("ok")]
            r = np.array([o["rescued"] for o in out], float); f = np.array([o["fell"] for o in out], float)
            print(f"ESCAPE-T {L.DURATION:.0f} s {name:22s} rescued {r.mean():.2f} +- {1.96 * np.sqrt(r.mean() * (1 - r.mean()) / len(r)):.2f} | fell {f.mean():.2f} (n={len(out)})", flush=True)


if __name__ == "__main__":
    main()
