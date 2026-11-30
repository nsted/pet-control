"""Large-sample comparison for the ledge escape (rescued = no fall, none beyond the edge, head >= 3 cm inside after 4 s from rest with 1-2 modules over the edge): every baseline and the searched gait on
the SAME 240 fresh placements, with a 95 % interval (the search's own estimate was selection-biased: 0.79 in search, 0.50 on 22 fresh placements).

    python scripts/selfmodel/ledge_escape_eval.py
"""

from __future__ import annotations

import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_escape_search as L  # noqa: E402
from r7_gaits import OBJECTIVES  # noqa: E402

N = 240


def main() -> None:
    res = json.loads(Path("data/selfmodel/ledge_escape.json").read_text())
    cands = {"stand still": np.zeros(11)} | {f"r7 {k}": L.R7.table[k]["params"] for k in OBJECTIVES} | {"ORACLE inward r7 gait": "ORACLE", "searched escape gait": np.array(res["best_params"])}
    with get_context("spawn").Pool(8) as pool:
        for name, p in cands.items():
            out = [r for r in pool.map(L.episode, [(p if isinstance(p, str) else list(p), 50_000 + 11 * i + 3) for i in range(N)]) if r.get("ok")]
            r = np.array([o["rescued"] for o in out], float); f = np.array([o["fell"] for o in out], float)
            by_k = {k: float(np.mean([o["rescued"] for o in out if o["k"] == k])) for k in (1, 2)}
            ci = 1.96 * np.sqrt(r.mean() * (1 - r.mean()) / len(r))
            print(f"ESCAPE-EVAL {name:24s} rescued {r.mean():.2f} +- {ci:.2f} | fell {f.mean():.2f} | by overhang k=1: {by_k[1]:.2f}, k=2: {by_k[2]:.2f} (n={len(out)})", flush=True)
    print("ESCAPE-EVAL_DONE", flush=True)


if __name__ == "__main__":
    main()
