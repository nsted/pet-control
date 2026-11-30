"""Can the exploration probes estimate an object's SIZE? Cylinder radius (pole 2-3 cm, small 5-8 cm, large 12-18 cm) regressed from proprioceptive probe features (wrap with the forward-kinematics shape readout,
scan, touch), held-out instances, 5 folds by instance id. Reports mean absolute error vs always predicting the mean.

    python scripts/selfmodel/probe_size.py data/selfmodel/probes_v2.pkl
"""

from __future__ import annotations

import pickle
import sys
from pathlib import Path

import numpy as np
from sklearn.ensemble import RandomForestRegressor

sys.argv.append("--fk")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_analysis as A  # noqa: E402


def main() -> None:
    trials = pickle.load(open(sys.argv[1], "rb"))
    by: dict = {}
    for t in trials:
        by.setdefault((t["cls"], t["inst"]), {})[t["probe"]] = t
    keys = [k for k, v in by.items() if k[0] in ("pole", "cyl_small", "cyl_large") and all(p in v for p in A.PROBES)]
    y = np.array([by[k]["touch"]["info"]["r"] for k in keys]) * 100
    fold = np.array([k[1] % 5 for k in keys])
    print(f"{len(keys)} cylinder instances; radius range {y.min():.1f}-{y.max():.1f} cm, std {y.std():.1f} cm; always-mean MAE {np.mean(np.abs(y - y.mean())):.2f} cm")
    for name, probes in (("touch", ("touch",)), ("wrap + FK shape", ("wrap",)), ("scan", ("scan",)), ("touch + wrap", ("touch", "wrap")), ("all four", A.PROBES)):
        X = np.nan_to_num(np.stack([np.concatenate([A.feats(by[k][p]) for p in probes]) for k in keys]))
        pred = np.zeros(len(keys))
        for f in range(5):
            rf = RandomForestRegressor(300, random_state=0, n_jobs=3).fit(X[fold != f], y[fold != f]); pred[fold == f] = rf.predict(X[fold == f])
        mae = float(np.mean(np.abs(pred - y)))
        cls = np.array([k[0] for k in keys])
        per = {c: float(np.mean(np.abs(pred - y)[cls == c])) for c in ("pole", "cyl_small", "cyl_large")}
        print(f"  {name:16s} MAE {mae:5.2f} cm | per class " + ", ".join(f"{c} {v:.2f}" for c, v in per.items()) + f" | correlation {np.corrcoef(pred, y)[0, 1]:.2f}")


if __name__ == "__main__":
    main()
