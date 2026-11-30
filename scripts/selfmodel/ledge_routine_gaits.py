"""Jointly optimise the three roll-specific ESCAPE GAITS (33 CPG parameters) inside the full ledge routine (detector in the loop, tuned timings and threshold from ledge_routine_tune.json), on the END-TO-END
fall rate with the 60 % activity floor. Warm start: the per-roll gaits found from rest (ledge_escape_by_roll.json), sigma 0.12. 30 episodes per candidate with fresh seeds each generation; final comparison on
150 fresh episodes against the routine with the original gaits.

    python scripts/selfmodel/ledge_routine_gaits.py
"""

from __future__ import annotations

import json
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import cma
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_escape_search as LE  # noqa: E402
import ledge_routine as LR  # noqa: E402

UNPROTECTED_CMS = 17.8


def to_params(u):
    u = np.asarray(u).reshape(3, 11)
    return [(LE.LO + np.clip(r, 0, 1) * (LE.HI - LE.LO)).tolist() for r in u]


def evaluate(pool, rp, seeds):
    res = pool.map(LR.run, [(s, "detector", rp) for s in seeds])
    fell = float(np.mean([r["fell"] for r in res])); speed = float(np.mean([r["path"] / r["seconds"] for r in res]) * 100)
    resp = float(np.mean([r["resp_frac"] for r in res]))
    return (1 - fell) - 3.0 * max(0.0, 0.6 - speed / UNPROTECTED_CMS), fell, speed, resp


def main() -> None:
    net, mu, sd, thr, centres, esc_params, sc, Y, O = LR.build()
    tuned = json.loads(Path("data/selfmodel/ledge_routine_tune.json").read_text())["best"]
    u0 = np.concatenate([(np.array(p) - LE.LO) / (LE.HI - LE.LO) for p in esc_params])
    t0 = time.time()
    with get_context("spawn").Pool(8, initializer=LR.init_worker, initargs=({k: v for k, v in net.state_dict().items()}, mu, sd, thr, centres, esc_params)) as pool:
        es = cma.CMAEvolutionStrategy(np.clip(u0, 0.02, 0.98).tolist(), 0.12, {"bounds": [0, 1], "popsize": 14, "seed": 1, "verbose": -9})
        best = (-9, None, None)
        for gen in range(25):
            cands = es.ask()
            seeds = list(range(70000 + gen * 100, 70000 + gen * 100 + 30))
            res = [evaluate(pool, {**tuned, "esc": to_params(c)}, seeds) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], to_params(cands[i]), res[i])
            print(f"GAITS gen {gen + 1}/25 best {best[0]:+.2f} (fell {best[2][1]:.2f}, speed {best[2][2]:.1f}, responding {best[2][3]:.2f}) [{time.time() - t0:.0f}s]", flush=True)
        fresh = list(range(90000, 90150))
        new = evaluate(pool, {**tuned, "esc": best[1]}, fresh)
        old = evaluate(pool, dict(tuned), fresh)
        Path("data/selfmodel/ledge_routine_gaits.json").write_text(json.dumps({"esc": best[1], "tuned": tuned, "fresh_new": new, "fresh_old": old}, indent=1))
        print(f"GAITS_DONE FRESH 150 episodes: jointly optimised gaits fell {new[1]:.2f}, speed {new[2]:.1f} cm/s, responding {new[3]:.2f} | original gaits fell {old[1]:.2f}, speed {old[2]:.1f}, responding {old[3]:.2f}", flush=True)


if __name__ == "__main__":
    main()
