"""Escape gait per resting roll: (1) rescue / fall rates of the searched gait and the r7 gaits BY roll (0 / 120 / 240 deg) on 90 fresh placements each; (2) a CMA-ES escape gait searched separately for each
roll (24 placements per candidate, 15 generations), re-scored on 150 fresh placements of that roll.

    python scripts/selfmodel/ledge_escape_by_roll.py
"""

from __future__ import annotations

import json
import sys
from multiprocessing import get_context
from pathlib import Path

import cma
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_escape_search as L  # noqa: E402

ROLLS = (0.0, 120.0, 240.0)


def rate(pool, p, roll, n, seed0):
    out = [r for r in pool.map(L.episode, [(p, seed0 + 11 * i + 3, roll) for i in range(n)]) if r.get("ok")]
    r = np.array([o["rescued"] for o in out], float); f = np.array([o["fell"] for o in out], float)
    return float(r.mean()), float(f.mean()), len(out), float(1.96 * np.sqrt(r.mean() * (1 - r.mean()) / max(len(r), 1)))


def main() -> None:
    res = json.loads(Path("data/selfmodel/ledge_escape.json").read_text())
    with get_context("spawn").Pool(8) as pool:
        cands = {"searched (all rolls)": list(res["best_params"]), "r7 forward": list(L.R7.table["forward"]["params"]), "r7 turn_right": list(L.R7.table["turn_right"]["params"]), "r7 turn_left": list(L.R7.table["turn_left"]["params"])}
        for name, p in cands.items():
            row = [rate(pool, p, roll, 90, 70_000) for roll in ROLLS]
            print(f"ROLL {name:22s} " + " | ".join(f"roll {int(r_)}: rescued {x[0]:.2f}+-{x[3]:.2f} fell {x[1]:.2f}" for r_, x in zip(ROLLS, row)), flush=True)
        out = {}
        for roll in ROLLS:
            es = cma.CMAEvolutionStrategy([0.5] * 11, 0.3, {"bounds": [0, 1], "popsize": 16, "seed": 1, "verbose": -9})
            best = (-9, None)
            for gen in range(15):
                cs = es.ask()
                sc = []
                for c in cs:
                    p = (L.LO + np.array(c) * (L.HI - L.LO)).tolist()
                    r = rate(pool, p, roll, 24, gen * 997)
                    sc.append(r[0] - 0.3 * r[1])
                es.tell(cs, [-x for x in sc])
                i = int(np.argmax(sc))
                if sc[i] > best[0]:
                    best = (sc[i], (L.LO + np.array(cs[i]) * (L.HI - L.LO)).tolist())
            fin = rate(pool, best[1], roll, 150, 900_000)
            out[str(int(roll))] = {"params": best[1], "fresh_rescued": fin[0], "fresh_fell": fin[1], "n": fin[2]}
            print(f"ROLL-SEARCH roll {int(roll)}: search score {best[0]:+.2f} | FRESH rescued {fin[0]:.2f}+-{fin[3]:.2f}, fell {fin[1]:.2f} (n={fin[2]})", flush=True)
        Path("data/selfmodel/ledge_escape_by_roll.json").write_text(json.dumps(out, indent=1))
    print("ROLL_DONE", flush=True)


if __name__ == "__main__":
    main()
