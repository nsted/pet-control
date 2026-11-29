"""Chain v6 (waits for chain v5): self-righting skill v2 (reward = up_dot + a flatness bonus once upright, so the hand-over pose suits the locomotion student) trained from the v1 skill, then the composite evaluation per start
type. Log data/rl/overnight6.log, report OVERNIGHT_REPORT6.md. Sim only; one job at a time."""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
LOG = ROOT / "data/rl/overnight6.log"
ENV = {**os.environ, "PYTHONPATH": "scripts/rl:.", "PETCTL_WATCHDOG_SHARE_JUMP": "10", "PETCTL_WATCHDOG_METRIC_GAIN": "0.002"}
events: list[dict] = []


def log(m: str) -> None:
    """Append a timestamped line."""
    with LOG.open("a") as f:
        f.write(time.strftime("%Y-%m-%d %H:%M:%S ") + m + "\n")


def sh(cmd: str) -> int:
    """Run a command."""
    log("RUN " + cmd)
    r = subprocess.run(cmd, shell=True, env=ENV, capture_output=True, text=True)
    log(f"exit {r.returncode}: " + (r.stdout.strip().splitlines() or [""])[-1][:300])
    return r.returncode


def ev(step: str, run: str, result: str, decision: str) -> None:
    """Record an event."""
    events.append({"step": step, "run": run, "result": result, "decision": decision})
    log(f"EVENT {step} {run}: {result} -> {decision}")
    rows = ["# OVERNIGHT_REPORT6", "", "| step | run | result | decision |", "|---|---|---|---|"] + [f"| {e['step']} | {e['run']} | {e['result']} | {e['decision']} |" for e in events]
    (ROOT / "docs/plans/OVERNIGHT_REPORT6.md").write_text("\n".join(rows) + "\n")


def idle() -> None:
    """Wait for chain v5 and any training."""
    while subprocess.run("pgrep -f 's3_overnight5.py|train_s3.py|s3_distill'", shell=True, capture_output=True).stdout.strip():
        time.sleep(30)


def main() -> int:
    """Righting v2 and the composite."""
    idle()
    cur, student = "data/rl/s3r_right0", "data/rl/s3_student_s3d"
    for k in range(3):
        out = f"data/rl/s3r2_right{k}"
        sh(f"python scripts/rl/launch_run.py pilot --steps 3000000 -- python scripts/rl/train_s3.py --steps 3000000 --hist 10 --clock --task right_up --init-from {cur} --out {out}")
        if not (Path(out) / "model.zip").exists():
            break
        sh(f"python scripts/rl/eval_s3_rightup.py {out}")
        sh(f"python scripts/rl/eval_s3_composite.py {student} {out}")
        r = json.loads((Path(out) / "eval_rightup.json").read_text())
        c = json.loads((Path(student) / "eval_composite.json").read_text())
        ev(f"self-righting v2 try {k + 1}", out, f"righting {({s: round(v['success'], 2) for s, v in r.items() if s != 'pass'})}; composite {({s: round(v, 3) for s, v in c.items() if s != 'pass'})}", "pass" if c["pass"] else "continue")
        cur = out
        if c["pass"]:
            Path("docs/media/s3_locomotion/overnight").mkdir(parents=True, exist_ok=True)
            sh(f"python scripts/rl/render_s3.py --run {out} --fixed stop --out docs/media/s3_locomotion/overnight/s3r2_selfright.mp4 --label 'self-righting v2'")
            break
    ev("chain6", cur, "done", "next: hack tests, seeds, frozen suites, combined, energy / speed shaping")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
