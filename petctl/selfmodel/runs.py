"""Immutable run directories with a manifest: ``data/selfmodel/runs/<date>_<name>/``."""

from __future__ import annotations

import datetime as dt
import json
import subprocess
from pathlib import Path
from typing import Any

RUNS_DIR = Path("data/selfmodel/runs")
INTERFACE_VERSIONS = {"predictor": 1, "transition_log": 1, "obs_spec": 1}


def _git(*args: str) -> str:
    try:
        return subprocess.run(["git", *args], capture_output=True, text=True, check=True).stdout.strip()
    except Exception:  # noqa: BLE001
        return "unknown"


def new_run(name: str, kind: str, profile_name: str, fingerprint: str, seed: int, extra: dict[str, Any] | None = None, root: Path = RUNS_DIR) -> Path:
    """Create ``<root>/<date>_<name>`` (never reuses a name: a suffix is added) and write ``manifest.json``."""
    base = f"{dt.date.today():%Y%m%d}_{name}"
    path = root / base
    i = 1
    while path.exists():
        i += 1
        path = root / f"{base}_{i}"
    path.mkdir(parents=True)
    manifest = {"name": path.name, "kind": kind, "created": dt.datetime.now().isoformat(timespec="seconds"), "git_commit": _git("rev-parse", "HEAD"),
                "git_dirty": bool(_git("status", "--porcelain")), "plant_profile": profile_name, "plant_fingerprint": fingerprint, "seed": seed,
                "interfaces": INTERFACE_VERSIONS, **(extra or {})}
    (path / "manifest.json").write_text(json.dumps(manifest, indent=2))
    root.mkdir(parents=True, exist_ok=True)
    try:                                                   # parallel runs may race on this convenience link; the run itself is already complete
        (root / "latest").unlink(missing_ok=True)
        (root / "latest").symlink_to(path.name)
    except FileExistsError:
        pass
    return path


def update_manifest(run: Path, **fields: Any) -> None:
    """Merge ``fields`` into the run's manifest (results, dependencies); existing identity fields must not change."""
    m = json.loads((run / "manifest.json").read_text())
    for k in ("name", "plant_fingerprint", "git_commit", "seed"):
        if k in fields and fields[k] != m.get(k):
            raise ValueError(f"manifest field {k} is immutable")
    m.update(fields)
    (run / "manifest.json").write_text(json.dumps(m, indent=2))
