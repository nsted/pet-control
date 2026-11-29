"""Unattended S3 curriculum chain (sim only, one job at a time, every training run through scripts/rl/launch_run.py). Log: data/rl/overnight.log, decisions: data/rl/overnight_state.json, morning table:
docs/plans/OVERNIGHT_REPORT.md. Stops after a stage fails twice (the second try = 3M more steps from its own checkpoint) or when the S3d stage passes.

Chain: wait for the forward-upright expert -> overfit eval -> (extra expert runs if < 0.3) -> DAgger distillation of the two upright experts -> S3a eval -> PPO S3a if needed -> S3b -> S3c -> S3d, each stage warm-started
from the previous one with the pass criteria of the expert's table (METHOD_REVIEWS 2026-11-28); a captioned video of every passing stage goes to docs/media/s3_locomotion/overnight/.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
LOG = ROOT / "data/rl/overnight.log"
STATE = ROOT / "data/rl/overnight_state.json"
ENV = {**os.environ, "PYTHONPATH": ".", "PETCTL_WATCHDOG_SHARE_JUMP": "10", "PETCTL_WATCHDOG_METRIC_GAIN": "0.002"}
STAGE_FAM = {"a": ["forward", "back"], "b": ["left", "right"], "c": ["turn_left", "turn_right"], "d": ["combined"]}
OLD = {"b": ["forward", "back"], "c": ["forward", "back", "left", "right"], "d": ["forward", "back", "left", "right", "turn_left", "turn_right"]}


def log(msg: str) -> None:
    """Append a timestamped line."""
    with LOG.open("a") as f:
        f.write(time.strftime("%Y-%m-%d %H:%M:%S ") + msg + "\n")


def sh(cmd: str, env: dict | None = None) -> int:
    """Run a shell command to completion, logging its tail."""
    log("RUN " + cmd)
    r = subprocess.run(cmd, shell=True, env=env or ENV, capture_output=True, text=True)
    log(f"exit {r.returncode}: " + (r.stdout.strip().splitlines() or [""])[-1][:300])
    return r.returncode


def wait_idle() -> None:
    """Wait until no training driver runs."""
    while subprocess.run("pgrep -f 'train_s3.py|s3_distill.py'", shell=True, capture_output=True).stdout.strip():
        time.sleep(20)


def train(out: str, args: str, steps: int = 3_000_000) -> bool:
    """One launch_run pilot; True if it produced a checkpoint (a watchdog stop still leaves one)."""
    wait_idle()
    sh(f"python scripts/rl/launch_run.py pilot --steps {steps} -- python scripts/rl/train_s3.py --steps {steps} --hist 10 --clock {args} --out {out}")
    ok = (Path(out) / "model.zip").exists()
    stop = Path(out) / "STOP_watchdog"
    log(f"train {out}: model={ok} watchdog_stop={stop.read_text().splitlines()[0] if stop.exists() else None}")
    return ok


def stage_eval(run: str, fams: list[str]) -> dict:
    """Deterministic per-family eval; returns {family: (seg0, seg1)} means."""
    sh(f"python scripts/rl/eval_s3_stage.py {run} {' '.join(fams)}")
    d = json.loads((Path(run) / "eval_stage.json").read_text())
    return {f: (d[f]["seg0"][0], d[f]["seg1"][0]) for f in fams}


def passes(res: dict, fams: list[str], bar: float, seg_bar: float) -> bool:
    """Every family: mean of its two segments >= bar and each segment >= seg_bar."""
    return all((a + b) / 2 >= bar and min(a, b) >= seg_bar for a, b in (res[f] for f in fams))


def save(state: dict) -> None:
    """Persist decisions and write the morning report."""
    STATE.write_text(json.dumps(state, indent=1))
    lines = ["# OVERNIGHT_REPORT (written by scripts/rl/s3_overnight.py)", "", "| stage / step | run | result | decision |", "|---|---|---|---|"]
    for e in state["events"]:
        lines.append(f"| {e['step']} | {e['run']} | {e['result']} | {e['decision']} |")
    (ROOT / "docs/plans/OVERNIGHT_REPORT.md").write_text("\n".join(lines) + "\n")


def video(run: str, fams: list[str], name: str) -> None:
    """Captioned video of a passing stage (best effort)."""
    Path("docs/media/s3_locomotion/overnight").mkdir(parents=True, exist_ok=True)
    sh(f"python scripts/rl/render_s3.py --run {run} --fixed {','.join(fams)} --out docs/media/s3_locomotion/overnight/{name}.mp4 --label '{name}'")


def main() -> int:
    """Run the chain."""
    state: dict = {"events": []}

    def ev(step: str, run: str, result: str, decision: str) -> None:
        state["events"].append({"step": step, "run": run, "result": result, "decision": decision})
        log(f"EVENT {step} {run}: {result} -> {decision}")
        save(state)

    log("overnight chain started")
    wait_idle()
    # 1. forward upright expert (fwdupright3 is already running / finished)
    fwd = "data/rl/s3_dev_fwdupright3"
    for k in range(4):
        sh(f"python scripts/rl/eval_s3_overfit.py {fwd}")
        d = json.loads((Path(fwd) / "eval_overfit.json").read_text())
        t0, t1 = d["seg0_T"][0], d["seg1_T"][0]
        ev("forward upright expert", fwd, f"T_seg0 {t0:.3f}, T_seg1 {t1:.3f}", "pass" if (t0 >= 0.3 and t1 >= 0.2) else "continue")
        if t0 >= 0.3 and t1 >= 0.2:
            break
        nxt = f"data/rl/s3_dev_fwdupright{4 + k}"
        if not train(nxt, f"--overfit --cmd=0.1,0,0 --init-from {fwd}"):
            break
        fwd = nxt
    # 2. distil the two upright experts
    wait_idle()
    sh(f"python scripts/rl/s3_distill.py --fwd {fwd} --back data/rl/s3_dev_backexpert2 --out data/rl/s3a_student2", ENV)
    cur = "data/rl/s3a_student2"
    res = stage_eval(cur, STAGE_FAM["a"])
    ev("S3a student (distilled)", cur, str({k: tuple(round(x, 3) for x in v) for k, v in res.items()}), "pass" if passes(res, STAGE_FAM["a"], 0.3, 0.2) else "fine-tune with PPO")
    stage = "a"
    for attempt in range(2):
        if passes(res, STAGE_FAM[stage], 0.3 if stage == "a" else 0.25, 0.2 if stage == "a" else 0.1):
            break
        out = f"data/rl/s3{stage}_ft{attempt}"
        new, old = STAGE_FAM[stage], OLD.get(stage, [])
        fams_arg = f"--stage {stage}"
        if not train(out, f"{fams_arg} --init-from {cur}"):
            break
        cur = out
        res = stage_eval(cur, STAGE_FAM[stage] + OLD.get(stage, []))
        ev(f"S3{stage} PPO attempt {attempt + 1}", cur, str({k: tuple(round(x, 3) for x in v) for k, v in res.items()}),
           "pass" if passes(res, STAGE_FAM[stage], 0.3 if stage == "a" else 0.25, 0.2 if stage == "a" else 0.1) else "retry / stop")
    if not passes(res, STAGE_FAM["a"], 0.3, 0.2):
        ev("chain", cur, "S3a not passed after two PPO attempts", "STOP (method review needed)")
        return 0
    video(cur, STAGE_FAM["a"], "s3a_pass")
    # 3. S3b .. S3d
    for stage in ("b", "c", "d"):
        passed = False
        for attempt in range(2):
            out = f"data/rl/s3{stage}_run{attempt}"
            if not train(out, f"--stage {stage} --init-from {cur}"):
                break
            fams = STAGE_FAM[stage] + OLD[stage]
            res = stage_eval(out, fams)
            new_ok = passes(res, STAGE_FAM[stage], 0.25 if stage != "d" else 0.15, 0.1)
            old_prev = state.get("old_values", {})
            old_ok = all(((res[f][0] + res[f][1]) / 2) >= 0.8 * old_prev.get(f, 0.3) for f in OLD[stage]) if old_prev else True
            ev(f"S3{stage} attempt {attempt + 1}", out, str({k: tuple(round(x, 3) for x in v) for k, v in res.items()}), "pass" if (new_ok and old_ok) else "retry / stop")
            cur = out
            if new_ok and old_ok:
                passed = True
                state["old_values"] = {f: (res[f][0] + res[f][1]) / 2 for f in fams}
                video(out, fams[:4], f"s3{stage}_pass")
                break
        if not passed:
            ev("chain", cur, f"S3{stage} not passed", "STOP (method review needed)")
            return 0
    ev("chain", cur, "S3a-S3d passed", "DONE (next: start mix S3e, ladder S3f)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
