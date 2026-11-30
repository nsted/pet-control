"""CMA-ES over the ledge routine's own knobs (freeze s, escape s, cool-down s, detector threshold) on the END-TO-END outcome, with an activity floor: the robot must keep at least 60 % of the unprotected wander speed.

score = (1 - fall rate over 60 s) - 3 x max(0, 0.6 - speed / unprotected speed); 30 held-out-style episodes per candidate (new seeds each generation), final re-score on 100 fresh episodes.

    python scripts/selfmodel/ledge_routine_tune.py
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
import ledge_routine as LR  # noqa: E402

LO = np.array([0.0, 1.0, 0.0, 0.0])                                         # freeze, escape, cooldown, threshold quantile position
HI = np.array([2.0, 6.0, 6.0, 1.0])
UNPROTECTED_CMS = 17.8


def decode(u, tgrid):
    v = LO + np.array(u) * (HI - LO)
    thr = float(np.interp(v[3], np.linspace(0, 1, len(tgrid)), tgrid))
    return {"freeze": float(v[0]), "escape": float(v[1]), "cooldown": float(v[2]), "thr": thr}


def evaluate(pool, rp, seeds):
    res = pool.map(LR.run, [(s, "detector", rp) for s in seeds])
    fell = float(np.mean([r["fell"] for r in res]))
    speed = float(np.mean([r["path"] / r["seconds"] for r in res]) * 100)
    resp = float(np.mean([r["resp_frac"] for r in res]))
    score = (1 - fell) - 3.0 * max(0.0, 0.6 - speed / UNPROTECTED_CMS)
    return score, fell, speed, resp


def main() -> None:
    net, mu, sd, thr, centres, esc_params, sc, Y, O = LR.build()
    allneg = np.concatenate([s[y < 0.5] for s, y in zip(sc, Y[320:])])
    tgrid = [float(np.quantile(allneg, q)) for q in np.linspace(0.5, 0.9995, 40)]
    t0 = time.time()
    with get_context("spawn").Pool(8, initializer=LR.init_worker, initargs=({k: v for k, v in net.state_dict().items()}, mu, sd, thr, centres, esc_params)) as pool:
        es = cma.CMAEvolutionStrategy([0.3, 0.5, 0.5, 0.8], 0.25, {"bounds": [0, 1], "popsize": 10, "seed": 1, "verbose": -9})
        best = (-9, None, None)
        for gen in range(12):
            cands = es.ask()
            seeds = list(range(30000 + gen * 100, 30000 + gen * 100 + 30))
            res = [evaluate(pool, decode(c, tgrid), seeds) for c in cands]
            es.tell(cands, [-r[0] for r in res])
            i = int(np.argmax([r[0] for r in res]))
            if res[i][0] > best[0]:
                best = (res[i][0], decode(cands[i], tgrid), res[i])
            print(f"TUNE gen {gen + 1}/12 best {best[0]:+.2f} (fell {best[2][1]:.2f}, speed {best[2][2]:.1f} cm/s, responding {best[2][3]:.2f}) {json.dumps({k: round(v, 2) for k, v in best[1].items()})} [{time.time() - t0:.0f}s]", flush=True)
        fin = evaluate(pool, best[1], list(range(40000, 40100)))
        base = evaluate(pool, {"freeze": 1.0, "escape": 4.0, "cooldown": 3.0, "thr": thr}, list(range(40000, 40100)))
        Path("data/selfmodel/ledge_routine_tune.json").write_text(json.dumps({"best": best[1], "fresh": fin, "default_fresh": base}, indent=1))
        print(f"TUNE_DONE best {json.dumps({k: round(v, 2) for k, v in best[1].items()})} | FRESH 100 episodes: fell {fin[1]:.2f}, speed {fin[2]:.1f} cm/s, responding {fin[3]:.2f} | default routine: fell {base[1]:.2f}, speed {base[2]:.1f}, responding {base[3]:.2f}", flush=True)


if __name__ == "__main__":
    main()
