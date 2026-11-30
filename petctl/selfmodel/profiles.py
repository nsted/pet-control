"""Named, immutable plant profiles plus a computed fingerprint of everything that defines the simulated plant."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco

from petctl.sim.model_builder import BuildParams, build_mjcf

PLANT_DIR = Path(__file__).resolve().parents[2] / "config" / "plants"
OBS_SPEC_VERSION = 1       # bump when the raw observation channels in petctl.selfmodel.env change
LATE_DEFAULTS = {"integrator": "implicitfast"}      # BuildParams fields added after profiles were first fingerprinted: omitted while at the default so older fingerprints stay valid


@dataclass
class PlantProfile:
    """A loaded profile: the raw JSON plus the resolved ``BuildParams``."""

    name: str
    raw: dict[str, Any]
    build: BuildParams

    @property
    def control_hz(self) -> float:
        """Control rate (Hz)."""
        return float(self.raw["control_hz"])

    @property
    def slew(self) -> float:
        """Maximum target change per control tick (rad)."""
        return float(self.raw["slew_rad_per_tick"])

    @property
    def noise(self) -> dict[str, float]:
        """Observation noise (1-sigma) per channel group."""
        return dict(self.raw["noise"])

    def fingerprint(self) -> str:
        """SHA-256 over the profile JSON, the resolved build parameters, the generated MJCF, the MuJoCo version and the observation spec version."""
        xml, _ = build_mjcf(self.build)
        blob = json.dumps({"raw": self.raw, "build": {k: repr(v) for k, v in sorted(self.build.__dict__.items()) if not (k in LATE_DEFAULTS and v == LATE_DEFAULTS[k])}, "mjcf": hashlib.sha256(xml.encode()).hexdigest(),
                           "mujoco": mujoco.__version__, "obs_spec": OBS_SPEC_VERSION}, sort_keys=True)
        return hashlib.sha256(blob.encode()).hexdigest()


def load_profile(name: str) -> PlantProfile:
    """Load ``config/plants/<name>.json``; if ``<name>.lock`` exists the profile hash must match it (profiles are immutable: edit = new name)."""
    path = PLANT_DIR / f"{name}.json"
    text = path.read_text()
    lock = PLANT_DIR / f"{name}.lock"
    if lock.exists() and lock.read_text().strip() != hashlib.sha256(text.encode()).hexdigest():
        raise ValueError(f"profile {name} was edited after it was locked; create a new profile name instead")
    raw = json.loads(text)
    b = dict(raw["build"])
    n = int(b["n_modules"])
    build = BuildParams(**b, cap_nm=(float(raw["cap_nm"]),) * (n - 1))
    return PlantProfile(raw["name"], raw, build)


def lock_profile(name: str) -> Path:
    """Write ``<name>.lock`` with the profile file hash (call once when a profile is first used for a run)."""
    path = PLANT_DIR / f"{name}.json"
    lock = PLANT_DIR / f"{name}.lock"
    if not lock.exists():
        lock.write_text(hashlib.sha256(path.read_text().encode()).hexdigest() + "\n")
    return lock
