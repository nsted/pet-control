"""Chain v3 (S3d-S3f). S3d: one expert per combined family (forward + turn left / right) from the S3c student, distil all experts + the stop teacher (hold the targets) into one student; S3e: PPO with all families,
the start mix (upright / sides / inverted / banked collapsed + post-gait), nominal plant; S3f: PPO with the L1 ladder (plant DR, slope, pushes, head mass). Evaluations: per family (eval_s3_stage), per start type and
per ladder level (eval_s3_robust). Log data/rl/overnight3.log, report docs/plans/OVERNIGHT_REPORT3.md. Sim only, one job at a time (launch_run.py)."""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
LOG = ROOT / "data/rl/overnight3.log"
ENV = {**os.environ, "PYTHONPATH": "scripts/rl:.", "PETCTL_WATCHDOG_SHARE_JUMP": "10", "PETCTL_WATCHDOG_METRIC_GAIN": "0.002"}
CMD = {"combined_left": "0.1,0,0.6", "combined_right": "0.1,0,-0.6"}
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
    rows = ["# OVERNIGHT_REPORT3", "", "| step | run | result | decision |", "|---|---|---|---|"] + [f"| {e['step']} | {e['run']} | {e['result']} | {e['decision']} |" for e in events]
    (ROOT / "docs/plans/OVERNIGHT_REPORT3.md").write_text("\n".join(rows) + "\n")


def idle() -> None:
    """Wait for other jobs."""
    while subprocess.run("pgrep -f 'train_s3.py|s3_distill'", shell=True, capture_output=True).stdout.strip():
        time.sleep(20)


def train(out: str, args: str, steps: int = 3_000_000) -> bool:
    """One launch_run pilot."""
    idle()
    sh(f"python scripts/rl/launch_run.py pilot --steps {steps} -- python scripts/rl/train_s3.py --steps {steps} --hist 10 --clock {args} --out {out}")
    return (Path(out) / "model.zip").exists()


def expert(fam: str, init: str) -> str | None:
    """Single-command expert (overfit eval T_seg0 >= 0.3 and T_seg1 >= 0.2), <= 4 tries."""
    cur = init
    for k in range(4):
        out = f"data/rl/s3x_{fam}{k}"
        if not train(out, f"--overfit --cmd={CMD[fam]} --init-from {cur}"):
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


def stage_eval(run: str, fams: list[str]) -> dict:
    """Per-family eval means."""
    sh(f"python scripts/rl/eval_s3_stage.py {run} {' '.join(fams)}")
    d = json.loads((Path(run) / "eval_stage.json").read_text())
    return {f: (d[f]["seg0"][0], d[f]["seg1"][0]) for f in fams}


def video(run: str, fams: str, name: str) -> None:
    """Captioned video."""
    Path("docs/media/s3_locomotion/overnight").mkdir(parents=True, exist_ok=True)
    sh(f"python scripts/rl/render_s3.py --run {run} --fixed {fams} --out docs/media/s3_locomotion/overnight/{name}.mp4 --label '{name}'")


def main() -> int:
    """S3d, S3e, S3f."""
    student = "data/rl/s3_student_s3c"
    experts = {"forward": "data/rl/s3_dev_fwdupright3", "back": "data/rl/s3_dev_backexpert2", "left": "data/rl/s3x_left0", "right": "data/rl/s3x_right0", "turn_left": "data/rl/s3x_turn_left0",
               "turn_right": "data/rl/s3x_turn_right0"}
    for fam in ("combined_left", "combined_right"):
        run = expert(fam, student)
        if run is None:
            ev("S3d", "-", f"expert {fam} did not pass", "STOP (method review needed)")
            return 0
        experts[fam] = run
    experts["stop"] = "ZERO"
    out = "data/rl/s3_student_s3d"
    idle()
    sh(f"python scripts/rl/s3_distill2.py --init {student} --experts {','.join(f'{k}={v}' for k, v in experts.items())} --out {out}")
    fams = [f for f in experts if f != "stop"] + ["stop"]
    res = stage_eval(out, fams)
    newok = all((res[f][0] + res[f][1]) / 2 >= 0.15 for f in ("combined_left", "combined_right"))
    stopok = (res["stop"][0] + res["stop"][1]) / 2 >= -0.5
    oldok = all((res[f][0] + res[f][1]) / 2 >= 0.32 for f in experts if f not in ("combined_left", "combined_right", "stop"))
    ev("S3d student (distilled 8 experts + stop teacher)", out, str({k: tuple(round(x, 3) for x in v) for k, v in res.items()}), "pass" if (newok and stopok and oldok) else "fail")
    video(out, "combined_left,combined_right,forward", "s3d_student")
    if not (newok and stopok and oldok):
        ev("S3d", out, "below the stage bar", "STOP (method review needed)")
        return 0
    student = out
    # S3e: start mix, nominal plant
    for attempt in range(2):
        o = f"data/rl/s3e_run{attempt}"
        if not train(o, f"--stage e --init-from {student}"):
            break
        sh(f"python scripts/rl/eval_s3_robust.py starts {o}")
        d = json.loads((Path(o) / "eval_starts.json").read_text())
        ev(f"S3e attempt {attempt + 1}", o, str({k: round(v, 3) for k, v in d.items() if k != "pass"}), "pass" if d["pass"] else "retry / stop")
        student = o
        if d["pass"]:
            break
    if not d["pass"]:
        ev("S3e", student, "start-type bar not met after two attempts", "STOP (method review needed)")
        return 0
    video(student, "forward,left,turn_left", "s3e_student")
    # S3f: ladder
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
    ev("chain3", student, "S3d-S3f " + ("DONE" if d["pass"] else "stopped at S3f"), "next: seeds 1-2 replay, hack tests, frozen S3 suites")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
