"""Exploration-ladder analysis: how well does each probe separate the objects, at what cost, and what is the cheapest sequence that stops once the answer is clear?

    python scripts/selfmodel/probe_analysis.py data/selfmodel/probes.pkl --tag v1
Features use proprioception ONLY (tau, err, q, qd, IMU, the wrap controller's own freeze flags); privileged contact data is used only for the contact-fraction cost column.
Folds: instance id mod 5 (same split for every probe). Classifier: random forest. Sequential rule: probes in order of mean duration; posterior = product of the per-probe posteriors (uniform prior);
stop when the largest posterior >= threshold.
"""

from __future__ import annotations

import itertools
import json
import pickle
import sys
from pathlib import Path

import numpy as np
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import confusion_matrix

sys.path.insert(0, str(Path(__file__).resolve().parent))
from probe_sim import CLASSES, PROBES  # noqa: E402

_FK: dict = {}
USE_FK = "--fk" in sys.argv


def fk_shape(q: np.ndarray) -> list[float]:
    """Body shape in the head frame from joint angles (the self-model's forward kinematics; here the sim's own FK stands in for the learned chain): 11 module positions, radius of gyration, head-tail distance."""
    if "env" not in _FK:
        from petctl.selfmodel.env import FloatEnv
        from petctl.selfmodel.profiles import load_profile
        _FK["env"] = FloatEnv(load_profile("float_v2"), 0)
    _, tr = _FK["env"].reset(np.asarray(q, float))
    pos = tr.pose[:, :3]
    c = pos.mean(0)
    return list(pos.ravel()) + [float(np.sqrt(((pos - c) ** 2).sum(1).mean())), float(np.linalg.norm(pos[0] - pos[-1]))]


GROUPS = {"wall": "flat_extended", "wide_block": "flat_extended", "box_small": "compact", "pole": "thin_round", "cyl_small": "thin_round", "cyl_large": "big_round"}


SKIP = 4                                       # drop the first ticks of every probe: the 80 ms command delay replays the approach gait's last targets (torque spike at the cap)


def common(t: dict) -> list[float]:
    e, tau = np.abs(t["err"])[SKIP:], np.abs(t["tau"])[SKIP:]
    return list(e.mean(0)) + list(e.max(0)) + list(tau.mean(0)) + list(tau.max(0)) + list(t["up"][SKIP:].mean(0)) + list(t["up"][SKIP:].std(0)) + list(t["gyro"][SKIP:].std(0))


def binned(vals: np.ndarray, n: int) -> list[float]:
    return [float(np.mean(c)) if len(c) else 0.0 for c in np.array_split(vals, n)]


def feats(t: dict) -> np.ndarray:
    f = common(t)
    err, tau, u, p = np.abs(t["err"]).max(1), np.abs(t["tau"]).mean(1), t["u"], t["probe"]
    if p == "touch":
        f += binned(err[SKIP:], 5) + binned(tau[SKIP:], 5)
    elif p == "scan":
        f += binned(err[:40], 5) + binned(err[40:120], 12) + binned(err[120:], 5) + binned(tau[40:120], 12)
        for seg in (slice(40, 120), slice(0, 40)):
            hit = np.where(err[seg] > 0.12)[0]
            f.append(float(u[seg][hit[0]]) if len(hit) else 9.0)
    elif p == "wrap":
        fr = t["frozen"].astype(float)
        f += list(fr.ravel()) + [fr[0].sum(), fr[1].sum()]
        q = t["q"]
        for sgn in (1, -1):
            idx = np.where(sgn * u > 1e-4)[0]
            if len(idx):
                f += list(q[idx[-1]] - q[idx[0]]) + [float(np.abs(u[idx]).max()), len(idx) * 0.05, float(err[idx].max())]
                if USE_FK:
                    f += fk_shape(q[idx[-1]])
            else:
                f += [0.0] * 10 + [0.0, 0.0, 0.0]
                if USE_FK:
                    f += [0.0] * 35
    elif p == "slide":
        for half in (slice(0, 70), slice(70, 140)):
            f += binned(err[half], 7) + binned(tau[half], 7) + binned(np.abs(t["qd"][half]).mean(1), 7)
    return np.array(f, dtype=np.float32)


def main() -> None:
    path = Path(sys.argv[1]); tag = sys.argv[sys.argv.index("--tag") + 1] if "--tag" in sys.argv else "v1"
    trials = pickle.load(open(path, "rb"))
    by: dict[tuple, dict] = {}
    for t in trials:
        by.setdefault((t["cls"], t["inst"]), {})[t["probe"]] = t
    keys = [k for k, v in by.items() if all(p in v for p in PROBES)]
    print(f"{len(trials)} trials; instances with all four probes: {len(keys)} of {len(by)}")
    y = np.array([CLASSES.index(k[0]) for k in keys]); fold = np.array([k[1] % 5 for k in keys])
    P = {}
    out = {"n_instances": len(keys), "probes": {}}
    ctrl = {"approach angle alone": np.array([[by[k]["touch"]["info"].get("psi", 0.0)] for k in keys]),
            "state in the first 4 ticks of contact (legitimate first-touch information)": np.array([list(np.abs(by[k]["touch"]["err"][:4]).mean(0)) + list(np.abs(by[k]["touch"]["tau"][:4]).mean(0)) + list(by[k]["touch"]["up"][:4].mean(0)) for k in keys])}
    out["controls"] = {}
    for cname, Xg in ctrl.items():
        pg = np.zeros(len(keys), int)
        for f in range(5):
            rf = RandomForestClassifier(200, random_state=0).fit(Xg[fold != f], y[fold != f]); pg[fold == f] = rf.predict(Xg[fold == f])
        out["controls"][cname] = float(np.mean(pg == y))
        print(f"CONTROL {cname}: accuracy {np.mean(pg == y):.2f} (chance {1 / len(CLASSES):.2f})")
    for p in PROBES:
        X = np.stack([feats(by[k][p]) for k in keys]); X = np.nan_to_num(X)
        prob = np.zeros((len(keys), len(CLASSES)))
        for f in range(5):
            tr, te = fold != f, fold == f
            rf = RandomForestClassifier(300, random_state=0, n_jobs=4, min_samples_leaf=1).fit(X[tr], y[tr])
            prob[np.ix_(te, rf.classes_)] = rf.predict_proba(X[te])
        P[p] = prob
        pred = prob.argmax(1)
        acc = float(np.mean(pred == y))
        grp = np.array([list(dict.fromkeys(GROUPS.values())).index(GROUPS[CLASSES[i]]) for i in y]); gpred = np.array([list(dict.fromkeys(GROUPS.values())).index(GROUPS[CLASSES[i]]) for i in pred])
        dur = float(np.mean([by[k][p]["duration"] for k in keys])); ptau = float(np.mean([np.abs(by[k][p]["tau"])[SKIP:].max(1).mean() for k in keys])); cf = float(np.mean([by[k][p]["mean_contact"] for k in keys]))
        cm = confusion_matrix(y, pred, labels=range(len(CLASSES)))
        out["probes"][p] = {"accuracy": acc, "group_accuracy": float(np.mean(grp == gpred)), "duration_s": dur, "peak_tau": ptau, "contact_fraction": cf, "confusion": cm.tolist()}
        print(f"\n=== probe {p}: 6-class accuracy {acc:.2f} (chance 0.17) | 4-group accuracy {np.mean(grp == gpred):.2f} | duration {dur:.1f} s | mean per-tick loudest |tau| {ptau:.2f} N.m | contact kept {cf:.2f}")
        print("  confusion (rows = true: " + ", ".join(CLASSES) + ")")
        for i, c in enumerate(CLASSES):
            print(f"   {c:11s} {cm[i]}")
    # all subsets, naive-Bayes product
    print("\n=== combinations (all probes in the subset are run): accuracy vs total duration")
    rows = []
    for r in range(1, 5):
        for sub in itertools.combinations(PROBES, r):
            post = np.ones_like(P[sub[0]])
            for p in sub:
                post = post * (P[p] + 1e-3)
            acc = float(np.mean(post.argmax(1) == y)); dur = sum(out["probes"][p]["duration_s"] for p in sub)
            rows.append((dur, acc, sub))
    for dur, acc, sub in sorted(rows):
        print(f"  {'+'.join(sub):30s} accuracy {acc:.2f}  duration {dur:5.1f} s")
    out["subsets"] = [{"probes": list(s), "accuracy": a, "duration_s": d} for d, a, s in rows]
    # sequential rule
    order = sorted(PROBES, key=lambda p: out["probes"][p]["duration_s"])
    print(f"\n=== sequential rule, order {order}: stop when the top posterior >= threshold")
    out["sequential"] = []
    for thr in (0.5, 0.6, 0.7, 0.8, 0.9, 0.95, 0.99):
        correct, cost, used = 0, 0.0, np.zeros(len(PROBES))
        for i in range(len(keys)):
            post = np.ones(len(CLASSES)) / len(CLASSES)
            for p in order:
                post = post * (P[p][i] + 1e-3); post /= post.sum()
                cost += out["probes"][p]["duration_s"]; used[PROBES.index(p)] += 1
                if post.max() >= thr:
                    break
            correct += int(post.argmax() == y[i])
        acc, c = correct / len(keys), cost / len(keys)
        out["sequential"].append({"threshold": thr, "accuracy": acc, "mean_duration_s": c, "probe_use": dict(zip(PROBES, (used / len(keys)).round(2).tolist()))})
        print(f"  threshold {thr:.2f}: accuracy {acc:.2f}, mean exploration time {c:5.1f} s, probe use " + " ".join(f"{p} {u / len(keys):.2f}" for p, u in zip(PROBES, used)))
    Path(f"data/selfmodel/probe_results_{tag}.json").write_text(json.dumps(out, indent=1))
    print(f"\nsaved data/selfmodel/probe_results_{tag}.json")


if __name__ == "__main__":
    main()
