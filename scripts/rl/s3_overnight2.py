"""Overnight chain v2 (after the PPO-curriculum S3b failed twice: a NEW direction needs its own expert, then distillation, the recipe that passed S3a). For each new family group: train one single-command expert
per family from the previous student (continuations of 3M steps until the overfit eval passes, <= 4 tries), distil all experts so far into one student (s3_distill2), evaluate every family, render videos.
Log data/rl/overnight2.log, report docs/plans/OVERNIGHT_REPORT2.md. Sim only; one job at a time; training through launch_run.py.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
LOG = ROOT / "data/rl/overnight2.log"
ENV = {**os.environ, "PYTHONPATH": "scripts/rl:.", "PETCTL_WATCHDOG_SHARE_JUMP": "10", "PETCTL_WATCHDOG_METRIC_GAIN": "0.002"}
CMD = {"forward": "0.1,0,0", "back": "-0.1,0,0", "left": "0,0.1,0", "right": "0,-0.1,0", "turn_left": "0,0,0.6", "turn_right": "0,0,-0.6"}
GROUPS = [("S3b", ["left", "right"]), ("S3c", ["turn_left", "turn_right"])]
events: list[dict] = []


def log(m: str) -> None:
    """Append a timestamped line."""
    with LOG.open("a") as f:
        f.write(time.strftime("%Y-%m-%d %H:%M:%S ") + m + "\n")


def sh(cmd: str) -> int:
    """Run a command to completion."""
    log("RUN " + cmd)
    r = subprocess.run(cmd, shell=True, env=ENV, capture_output=True, text=True)
    log(f"exit {r.returncode}: " + (r.stdout.strip().splitlines() or [""])[-1][:300])
    return r.returncode


def ev(step: str, run: str, result: str, decision: str) -> None:
    """Record an event (log + report)."""
    events.append({"step": step, "run": run, "result": result, "decision": decision})
    log(f"EVENT {step} {run}: {result} -> {decision}")
    rows = ["# OVERNIGHT_REPORT2", "", "| step | run | result | decision |", "|---|---|---|---|"] + [f"| {e['step']} | {e['run']} | {e['result']} | {e['decision']} |" for e in events]
    (ROOT / "docs/plans/OVERNIGHT_REPORT2.md").write_text("\n".join(rows) + "\n")


def idle() -> None:
    """Wait for any other training job."""
    while subprocess.run("pgrep -f 'train_s3.py|s3_distill'", shell=True, capture_output=True).stdout.strip():
        time.sleep(20)


def expert(fam: str, init: str) -> str | None:
    """Train a single-command expert for ``fam`` from ``init`` until the overfit eval passes (T_seg0 >= 0.3, T_seg1 >= 0.2); returns the run dir or None."""
    cur = init
    for k in range(4):
        out = f"data/rl/s3x_{fam}{k}"
        idle()
        sh(f"python scripts/rl/launch_run.py pilot --steps 3000000 -- python scripts/rl/train_s3.py --steps 3000000 --overfit --cmd={CMD[fam]} --hist 10 --clock --init-from {cur} --out {out}")
        if not (Path(out) / "model.zip").exists():
            return None
        sh(f"python scripts/rl/eval_s3_overfit.py {out}")
        d = json.loads((Path(out) / "eval_overfit.json").read_text())
        t0, t1 = d["seg0_T"][0], d["seg1_T"][0]
        ok = t0 >= 0.3 and t1 >= 0.2
        ev(f"expert {fam} try {k + 1}", out, f"T_seg0 {t0:.3f}, T_seg1 {t1:.3f}", "pass" if ok else "continue")
        cur = out
        if ok:
            return out
    return None


def main() -> int:
    """Run the groups."""
    student = "data/rl/s3a_student2"
    experts = {"forward": "data/rl/s3_dev_fwdupright3", "back": "data/rl/s3_dev_backexpert2"}
    for name, fams in GROUPS:
        for fam in fams:
            run = expert(fam, student)
            if run is None:
                ev(name, "-", f"expert {fam} did not pass in 4 tries", "STOP (method review needed)")
                return 0
            experts[fam] = run
        out = f"data/rl/s3_student_{name.lower()}"
        idle()
        sh(f"python scripts/rl/s3_distill2.py --init {student} --experts {','.join(f'{k}={v}' for k, v in experts.items())} --out {out}")
        allf = list(experts)
        sh(f"python scripts/rl/eval_s3_stage.py {out} {' '.join(allf)}")
        d = json.loads((Path(out) / "eval_stage.json").read_text())
        res = {f: (d[f]["seg0"][0], d[f]["seg1"][0]) for f in allf}
        newok = all((res[f][0] + res[f][1]) / 2 >= 0.25 and min(res[f]) >= 0.1 for f in fams)
        oldok = all((res[f][0] + res[f][1]) / 2 >= 0.8 * 0.4 for f in allf if f not in fams)
        ev(f"{name} student (distilled {len(allf)} experts)", out, str({k: tuple(round(x, 3) for x in v) for k, v in res.items()}), "pass" if (newok and oldok) else "fail")
        Path("docs/media/s3_locomotion/overnight").mkdir(parents=True, exist_ok=True)
        sh(f"python scripts/rl/render_s3.py --run {out} --fixed {','.join(allf[:4])} --out docs/media/s3_locomotion/overnight/{name.lower()}_student.mp4 --label '{name} student'")
        if not (newok and oldok):
            ev(name, out, "distilled student below the stage bar", "STOP (method review needed)")
            return 0
        student = out
    ev("chain2", student, "S3b and S3c passed", "DONE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
