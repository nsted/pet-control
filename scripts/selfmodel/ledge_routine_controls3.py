"""Duty-matched control: random escape bursts whose trigger probability is set so the robot responds as large a fraction of the time as the tuned routine (about 54 %): is the gap to the detector just extra
caution? 100 fresh episodes, same seeds as controls / controls2. Also random bursts at two higher rates for a dose-response picture."""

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
        for p in (0.0213, 0.047, 0.1, 0.3):
            rp = dict(best); rp["p"] = p
            res = pool.map(LR.run, [(s, "random", rp) for s in seeds])
            tot = sum(r["seconds"] for r in res)
            tf = [r["t_fall"] for r in res if r["fell"]]
            print(f"CONTROL3 random escape bursts p={p:<6} fell {np.mean([r['fell'] for r in res]):.2f} | median time to fall {np.median(tf) if tf else float('nan'):5.1f} s | speed {np.mean([r['path'] / r['seconds'] for r in res]) * 100:.1f} cm/s | "
                  f"responding {np.mean([r['resp_frac'] for r in res]) * 100:.0f}% | triggers {np.sum([r['n_trig'] for r in res]) / (tot / 60):.1f}/min", flush=True)
    print("CONTROL3_DONE", flush=True)


if __name__ == "__main__":
    main()
