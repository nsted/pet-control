"""Confirmatory run for the ledge routine headline numbers on 300 FRESH episodes per condition (95 % intervals): no response | default routine | tuned routine | random escape bursts at the tuned routine's duty."""

from __future__ import annotations

import json
import os
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_routine as LR  # noqa: E402


def main() -> None:
    net, mu, sd, thr, centres, esc_params, sc, Y, O = LR.build()
    tuned = json.loads(Path("data/selfmodel/ledge_routine_tune.json").read_text())["best"]
    seeds = list(range(110000, 110300))
    only = os.environ.get("CONFIRM_ONLY")
    conds = [("no response", "none", {}), ("default routine (freeze 1 s, escape 4 s, cool-down 3 s, 0.18 FA/s threshold)", "detector", {}), ("tuned routine", "detector", tuned),
             ("random escape bursts, duty matched (p 0.047)", "random", {**tuned, "p": 0.047}), ("detector + stand for the same time", "detstand", tuned)]
    if only:
        conds = [c for c in conds if c[1] in only.split(",") and c[0] != "default routine (freeze 1 s, escape 4 s, cool-down 3 s, 0.18 FA/s threshold)" or (c[1] in only.split(",") and "tuned" in c[0])]
    with get_context("spawn").Pool(8, initializer=LR.init_worker, initargs=({k: v for k, v in net.state_dict().items()}, mu, sd, thr, centres, esc_params)) as pool:
        for name, cond, rp in conds:
            res = pool.map(LR.run, [(s, cond, rp) for s in seeds])
            f = np.array([r["fell"] for r in res], float)
            ci = 1.96 * np.sqrt(f.mean() * (1 - f.mean()) / len(f))
            tf = [r["t_fall"] for r in res if r["fell"]]
            print(f"CONFIRM {name:78s} fell {f.mean():.2f} +- {ci:.2f} | median time to fall {np.median(tf) if tf else float('nan'):5.1f} s | speed {np.mean([r['path'] / r['seconds'] for r in res]) * 100:.1f} cm/s | "
                  f"responding {np.mean([r['resp_frac'] for r in res]) * 100:.0f}%", flush=True)
    print("CONFIRM_DONE", flush=True)


if __name__ == "__main__":
    main()
