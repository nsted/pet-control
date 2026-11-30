"""Controls for the tuned ledge routine: is the DETECTOR needed, or does any way of travelling less / bursting the escape gait give the same falls? 100 fresh episodes each:
 tuned routine (detector) | slow wander at the tuned routine's speed (no detector, no response) | random escape bursts at the same rate and timing (no detector) | no response.

    python scripts/selfmodel/ledge_routine_controls.py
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
        def summ(res):
            tot = sum(r["seconds"] for r in res)
            return {"fell": float(np.mean([r["fell"] for r in res])), "t_fall": float(np.median([r["t_fall"] for r in res if r["fell"]])) if any(r["fell"] for r in res) else float("nan"),
                    "speed": float(np.mean([r["path"] / r["seconds"] for r in res]) * 100), "resp": float(np.mean([r["resp_frac"] for r in res])), "trig_per_min": float(np.sum([r["n_trig"] for r in res]) / (tot / 60)),
                    "wander_s": float(sum(r["seconds"] * (1 - r["resp_frac"]) for r in res)), "ntrig": int(np.sum([r["n_trig"] for r in res]))}
        base = summ(pool.map(LR.run, [(s, "detector", best) for s in seeds]))
        print(f"CONTROL tuned routine (detector)       fell {base['fell']:.2f} | median time to fall {base['t_fall']:.1f} s | speed {base['speed']:.1f} cm/s | responding {base['resp'] * 100:.0f}% | triggers {base['trig_per_min']:.1f}/min", flush=True)
        scale = base["speed"] / 17.8
        r = summ(pool.map(LR.run, [(s, "slow", {"scale": scale}) for s in seeds]))
        print(f"CONTROL slow wander x{scale:.2f}, no detector   fell {r['fell']:.2f} | median time to fall {r['t_fall']:.1f} s | speed {r['speed']:.1f} cm/s | responding 0%", flush=True)
        p = base["ntrig"] / max(base["wander_s"] / LR.DT, 1.0)
        rp = dict(best); rp["p"] = p
        r = summ(pool.map(LR.run, [(s, "random", rp) for s in seeds]))
        print(f"CONTROL random escape bursts (p {p:.4f}/tick) fell {r['fell']:.2f} | median time to fall {r['t_fall']:.1f} s | speed {r['speed']:.1f} cm/s | responding {r['resp'] * 100:.0f}% | triggers {r['trig_per_min']:.1f}/min", flush=True)
        r = summ(pool.map(LR.run, [(s, "none", {}) for s in seeds]))
        print(f"CONTROL no response                    fell {r['fell']:.2f} | median time to fall {r['t_fall']:.1f} s | speed {r['speed']:.1f} cm/s", flush=True)
    print("CONTROL_DONE", flush=True)


if __name__ == "__main__":
    main()
