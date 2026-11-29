"""Chain v5: any-orientation locomotion by a SKILL SWITCH (the S3e PPO start-mix failed twice: upright gaits do not transfer to a body on its side / inverted). (1) self-righting expert (task right_up, non-upright starts,
from the S3d' student) until >= 80 % of episodes end upright from every start type (<= 4 tries of 3M steps); (2) composite evaluation (right-up while up_dot < 0.5, locomotion student while >= 0.8): per start M >= max(0.6 x upright, 0.15);
(3) S3f: ladder fine-tune of the locomotion student on upright starts (L1 plant DR, slopes, pushes, head mass), evaluated per ladder level (L3 >= 0.6 x L0 and >= 0.15). Log data/rl/overnight5.log, report OVERNIGHT_REPORT5.md."""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
LOG = ROOT / "data/rl/overnight5.log"
ENV = {**os.environ, "PYTHONPATH": "scripts/rl:.", "PETCTL_WATCHDOG_SHARE_JUMP": "10", "PETCTL_WATCHDOG_METRIC_GAIN": "0.002"}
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
    """Record an event."""
    events.append({"step": step, "run": run, "result": result, "decision": decision})
    log(f"EVENT {step} {run}: {result} -> {decision}")
    rows = ["# OVERNIGHT_REPORT5", "", "| step | run | result | decision |", "|---|---|---|---|"] + [f"| {e['step']} | {e['run']} | {e['result']} | {e['decision']} |" for e in events]
    (ROOT / "docs/plans/OVERNIGHT_REPORT5.md").write_text("\n".join(rows) + "\n")


def idle() -> None:
    """Wait for other jobs."""
    while subprocess.run("pgrep -f 'train_s3.py|s3_distill'", shell=True, capture_output=True).stdout.strip():
        time.sleep(20)


def train(out: str, args: str, steps: int = 3_000_000) -> bool:
    """One launch_run pilot."""
    idle()
    sh(f"python scripts/rl/launch_run.py pilot --steps {steps} -- python scripts/rl/train_s3.py --steps {steps} --hist 10 --clock {args} --out {out}")
    return (Path(out) / "model.zip").exists()


def video(run: str, fams: str, name: str) -> None:
    """Captioned video."""
    Path("docs/media/s3_locomotion/overnight").mkdir(parents=True, exist_ok=True)
    sh(f"python scripts/rl/render_s3.py --run {run} --fixed {fams} --out docs/media/s3_locomotion/overnight/{name}.mp4 --label '{name}'")


def main() -> int:
    """Self-righting skill, composite, ladder."""
    student = "data/rl/s3_student_s3d"
    cur, right = student, None
    for k in range(4):
        out = f"data/rl/s3r_right{k}"
        if not train(out, f"--task right_up --init-from {cur}"):
            break
        sh(f"python scripts/rl/eval_s3_rightup.py {out}")
        d = json.loads((Path(out) / "eval_rightup.json").read_text())
        ev(f"self-righting try {k + 1}", out, str({s: (round(v["success"], 2), round(v["median_time_s"], 1)) for s, v in d.items() if s != "pass"}), "pass" if d["pass"] else "continue")
        cur = out
        if d["pass"]:
            right = out
            break
    if right is None:
        ev("self-righting", cur, "not >= 80 % from every start in 4 tries", "STOP (method review needed)")
        return 0
    sh(f"python scripts/rl/eval_s3_composite.py {student} {right}")
    d = json.loads((Path(student) / "eval_composite.json").read_text())
    ev("composite (right-up + locomotion)", student, str({k: round(v, 3) for k, v in d.items() if k != "pass"}), "pass" if d["pass"] else "below the start-type bar")
    video(right, "stop", "s3r_selfright")
    # S3f ladder on the locomotion student (upright starts)
    for attempt in range(2):
        o = f"data/rl/s3f_run{attempt}"
        if not train(o, f"--stage f --init-from {student}"):
            break
        sh(f"python scripts/rl/eval_s3_robust.py ladder {o}")
        d = json.loads((Path(o) / "eval_ladder.json").read_text())
        ev(f"S3f attempt {attempt + 1}", o, str({k: round(v, 3) for k, v in d.items() if k != "pass"}), "pass" if d["pass"] else "retry / stop")
        student = o
        if d["pass"]:
            break
    ev("chain5", student, "done", "next: seeds 1-2, hack tests, frozen S3 suites, combined, energy / speed shaping")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
