"""One captioned video per finished S3 training run (the best: the run's final checkpoint on its best-scoring commanded family; <= 10 videos per hour). Loops until stopped; sim only.

    PYTHONPATH=. python scripts/rl/video_per_run.py          # scans data/rl/s3*/ every 2 minutes
Output: docs/media/s3_locomotion/per_run/<run>.mp4 (git-ignored); the index of rendered runs is docs/media/s3_locomotion/per_run/rendered.json.
"""

from __future__ import annotations

import json
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/media/s3_locomotion/per_run"
IDX = OUT / "rendered.json"
MAX_PER_HOUR = 10


def best_family(run: Path) -> tuple[str, str]:
    """(family, caption detail): the best-scoring family from the run's eval json if present, else the commanded family from its config."""
    for name in ("eval_stage.json", "eval_overfit.json"):
        f = run / name
        if f.exists():
            d = json.loads(f.read_text())
            if name == "eval_stage.json":
                fam = max(d, key=lambda k: (d[k]["seg0"][0] + d[k]["seg1"][0]) / 2)
                return fam, f"best family {fam} (eval T {(d[fam]['seg0'][0] + d[fam]['seg1'][0]) / 2:.2f})"
    cfg = json.loads((run / "config.json").read_text())["task_params"]
    if float(cfg.get("cmd_fixed", 0.0)) > 0:
        vx, vy, wz = cfg.get("cmd_vx", 0.0), cfg.get("cmd_vy", 0.0), cfg.get("cmd_wz", 0.0)
        fam = "forward" if vx > 0 else "back" if vx < 0 else "left" if vy > 0 else "right" if vy < 0 else "turn_left" if wz > 0 else "turn_right"
        return fam, f"commanded {fam}"
    new = str(cfg.get("families_new", "forward")).split(",")[0]
    return (new if new != "combined" else "combined"), f"stage family {new}"


def main() -> int:
    """Poll for finished runs and render one video each."""
    OUT.mkdir(parents=True, exist_ok=True)
    done = json.loads(IDX.read_text()) if IDX.exists() else {}
    times: list[float] = []
    while True:
        runs = sorted(p for p in (ROOT / "data/rl").glob("s3*") if p.is_dir() and (p / "model.zip").exists() and ((p / "meta.json").exists() or (p / "STOP_watchdog").exists()))
        for run in runs:
            if run.name in done:
                continue
            times = [t for t in times if time.time() - t < 3600]
            if len(times) >= MAX_PER_HOUR:
                break
            try:
                fam, detail = best_family(run)
                out = OUT / f"{run.name}.mp4"
                r = subprocess.run(["python", "scripts/rl/render_s3.py", "--run", str(run), "--fixed", fam, "--out", str(out), "--label", f"{run.name}: {detail}"], cwd=ROOT,
                                   env={"PYTHONPATH": ".", "PATH": __import__("os").environ["PATH"]}, capture_output=True, text=True, timeout=900)
                done[run.name] = {"video": str(out.relative_to(ROOT)) if out.exists() else None, "family": fam, "detail": detail, "returncode": r.returncode}
                IDX.write_text(json.dumps(done, indent=1))
                times.append(time.time())
            except Exception as e:  # noqa: BLE001
                done[run.name] = {"video": None, "error": str(e)[:200]}
                IDX.write_text(json.dumps(done, indent=1))
        time.sleep(120)


if __name__ == "__main__":
    raise SystemExit(main())
