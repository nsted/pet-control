"""More controls: does the ESCAPE GAIT matter, or does pausing near suspected edges do the work? Same tuned timings, 100 fresh episodes:
detector + escape gait (the tuned routine) | detector + STAND for the same time | random times + STAND (same rate) | random times + escape gait.
"""

from __future__ import annotations

import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_routine as LR  # noqa: E402


def main() -> None:
    net, mu, sd, thr, centres, esc_params, sc, Y, O = LR.build()
    best = json.loads(Path("data/selfmodel/ledge_routine_tune.json").read_text())["best"]
    seeds = list(range(50000, 50100))
    with get_context("spawn").Pool(8, initializer=LR.init_worker, initargs=({k: v for k, v in net.state_dict().items()}, mu, sd, thr, centres, esc_params)) as pool:
        def run(cond, rp):
            res = pool.map(LR.run, [(s, cond, rp) for s in seeds])
            tot = sum(r["seconds"] for r in res)
            return res, {"fell": float(np.mean([r["fell"] for r in res])), "speed": float(np.mean([r["path"] / r["seconds"] for r in res]) * 100), "resp": float(np.mean([r["resp_frac"] for r in res])),
                         "trig": float(np.sum([r["n_trig"] for r in res]) / (tot / 60)), "tf": float(np.median([r["t_fall"] for r in res if r["fell"]])) if any(r["fell"] for r in res) else float("nan")}
        res, m = run("detector", best)
        p = float(np.sum([r["n_trig"] for r in res]) / max(sum(r["seconds"] * (1 - r["resp_frac"]) for r in res) / LR.DT, 1.0))
        rp = dict(best); rp["p"] = p
        for name, cond, params in (("detector + escape gait (tuned routine)", "detector", best), ("detector + STAND the same time", "detstand", best), ("random times + STAND", "randstand", rp), ("random times + escape gait", "random", rp)):
            _, m = run(cond, params)
            print(f"CONTROL2 {name:40s} fell {m['fell']:.2f} | median time to fall {m['tf']:5.1f} s | speed {m['speed']:.1f} cm/s | responding {m['resp'] * 100:.0f}% | triggers {m['trig']:.1f}/min", flush=True)
    print("CONTROL2_DONE", flush=True)


if __name__ == "__main__":
    main()
