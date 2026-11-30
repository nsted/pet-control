"""Pause-and-probe ledge routine (no continuous detector): every `period` s of wandering the robot stands 0.5 s (roll estimate), slews to the SEARCHED REST POSTURE (rest_search.json best_q), holds it,
reads the mean quantised loudest joint torque over 0.5 s and escapes (roll-specific gait) if it exceeds a per-roll threshold, else resumes wandering. Thresholds: the `q` quantile of the supported
(0 modules overhanging) loudest torque per resting roll, calibrated with rest_posture_search.hold_trial (60 placements per roll). 100 episodes per setting, seeds shared with the detector routine's tuning set
(21000+), then 300 fresh episodes (110000+, same as ledge_routine_confirm.py) for the best setting.

    python scripts/selfmodel/ledge_routine_probe.py
"""

from __future__ import annotations

import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ledge_routine as LR  # noqa: E402
import rest_posture_search as RP  # noqa: E402

ROLLS = (0.0, 120.0, 240.0)


def calib(pool, q) -> dict:
    jobs = [(q, k, roll, 5000 + 100 * ri + 10 * k + j) for ri, roll in enumerate(ROLLS) for k in (0, 1, 2) for j in range(60)]
    res = pool.starmap(RP.hold_trial, jobs)
    loud = {}
    for (q_, k, roll, _), (v, held) in zip(jobs, res):
        if held and np.isfinite(v):
            loud.setdefault((roll, k), []).append(v)
    return {key: np.array(v) for key, v in loud.items()}


def summarize(res) -> str:
    f = np.array([r["fell"] for r in res], float)
    ci = 1.96 * np.sqrt(f.mean() * (1 - f.mean()) / len(f))
    return (f"fell {f.mean():.2f} +- {ci:.2f} | speed {np.mean([r['path'] / r['seconds'] for r in res]) * 100:.1f} cm/s | responding {np.mean([r['resp_frac'] for r in res]) * 100:.0f}% | "
            f"triggers {np.mean([r['n_trig'] for r in res]):.2f}/episode, false {np.mean([r['n_false'] for r in res]):.2f}")


def main() -> None:
    q = np.array(json.loads(Path("data/selfmodel/rest_search.json").read_text())["best_q"], float)
    net, mu, sd, thr, centres, esc_params, sc, Y, O = LR.build()
    with get_context("spawn").Pool(8) as cp:
        loud = calib(cp, q)
    for roll in ROLLS:
        sup = loud[(roll, 0)]
        print(f"PROBE calibration roll {roll:5.0f}: supported loudest torque median {np.median(sup):.2f} / 90th pct {np.quantile(sup, 0.9):.2f} N.m | k=1 median {np.median(loud[(roll, 1)]):.2f} | k=2 median {np.median(loud[(roll, 2)]):.2f}", flush=True)
    seeds = list(range(21000, 21100))
    results = {}
    with get_context("spawn").Pool(8, initializer=LR.init_worker, initargs=({k: v for k, v in net.state_dict().items()}, mu, sd, thr, centres, esc_params)) as pool:
        for qt in (0.8, 0.95):
            th = [float(np.quantile(loud[(roll, 0)], qt)) for roll in ROLLS]
            for period in (3.0, 6.0):
                rp = {"period": period, "probe_q": q.tolist(), "probe_thr": th}
                res = pool.map(LR.run, [(s, "probe", rp) for s in seeds])
                results[(qt, period)] = (res, rp)
                print(f"PROBE quantile {qt} period {period:.0f} s: {summarize(res)}", flush=True)
        best = min(results, key=lambda k: np.mean([r["fell"] for r in results[k][0]]) + 0.5 * max(0.0, 0.6 - np.mean([r["path"] / r["seconds"] for r in results[k][0]]) * 100 / 17.8))
        rp = results[best][1]
        fresh = pool.map(LR.run, [(s, "probe", rp) for s in range(110000, 110300)])
        print(f"PROBE_DONE best setting quantile {best[0]} period {best[1]:.0f} s, 300 fresh episodes: {summarize(fresh)}", flush=True)
        Path("data/selfmodel/ledge_routine_probe.json").write_text(json.dumps({"best": list(best), "rp": rp, "fresh": summarize(fresh)}, indent=1))


if __name__ == "__main__":
    main()
