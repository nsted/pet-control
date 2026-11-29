"""S3 task: track a body-frame velocity command from any start state (docs/plans/STAGE_3_GATES_PROPOSAL.md). DEV version until the owner approves the S3 suites.

Two 10 s command segments per 20 s episode; the segment frame (tail-to-head chord heading) is fixed at the start of each segment; no termination. Reward per tick = T of the last 1 s window (0 during the 1 s mask after
a switch), so standing still earns 0 and moving the wrong way is negative; on stop segments only a penalty for speed (never a reward for stillness). Homeostasis terms reuse the S2 definitions (bus, T_coil, action rate).
The scenario comes from ``reset(options={"scenario": {...}})`` (frozen evaluation) or is sampled from the families (training).
"""

from __future__ import annotations

from collections import deque
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from petctl.rl.config import EnvConfig
from petctl.rl.s3 import metrics as M
from petctl.rl.tasks.base import Task
from petctl.rl.tasks.pose_hold import BUS_MEAN_A, BUS_PEAK_A, T_KNEE_C, W_TCOIL

W_RATE = 0.005                                   # expert 2026-11-28: 0.05 made action_rate 19% of |reward| (share must stay <= 5%)

W_BUS_MEAN, W_BUS_PEAK = 0.05, 0.05             # rev. 1 item 8: 0.5 made the bus term 16x |T| (pilot 1: 73% of |reward|); the selector never exceeds 4 A, so a low weight costs it nothing
from petctl.sim.model_builder import PetSim

SEG_S = 10.0
MASK_S = 1.0
WINDOW_S = 1.0
STOP_PENALTY_W = 0.5
FAMILIES = ("forward", "back", "left", "right", "turn_left", "turn_right", "combined", "stop")
FAMILY_P = (0.12, 0.12, 0.12, 0.12, 0.10, 0.10, 0.17, 0.15)               # rev. 1 command shares per segment
START_TYPES = ("upright", "left", "right", "inverted", "collapsed", "postgait")
START_P = (0.30, 0.125, 0.125, 0.15, 0.15, 0.15)                           # rev. 1 training start mix
TARGET_LEAD_RAD = 0.6                                                      # rev. 1: a target never leads the measured angle by more than this (no wind-up)


def command_of(family: str, rng: np.random.Generator) -> np.ndarray:
    """A command (vx, vy, wz) in the segment frame: speeds 5-15 cm/s, turns 0.3-1.0 rad/s, combined = a translation with a turn."""
    v, w = float(rng.uniform(0.05, 0.15)), float(rng.uniform(0.3, 1.0))
    sgn = float(rng.choice([-1.0, 1.0]))
    return {"forward": np.array([v, 0, 0]), "back": np.array([-v, 0, 0]), "left": np.array([0, v, 0]), "right": np.array([0, -v, 0]), "turn_left": np.array([0, 0, w]),
            "turn_right": np.array([0, 0, -w]), "combined": np.array([v * rng.choice([-1, 1]), 0, sgn * w]), "stop": np.zeros(3),
            "combined_left": np.array([v, 0, w]), "combined_right": np.array([v, 0, -w])}[family]


class LocoCmd(Task):
    """Velocity-command tracking from any start (no termination)."""

    name = "loco_cmd"
    score_label = "mean T"
    terminate_on_flip = False
    target_lead_rad = TARGET_LEAD_RAD
    extra_obs_dim = 3             # the command (vx / 0.15, vy / 0.15, wz / 1.0) in the segment frame

    @classmethod
    def extra_dim(cls, params: dict[str, float]) -> int:
        """The command block (+ a sin/cos clock at 0.5 and 1.0 Hz when the ablation knob ``clock`` is on)."""
        return cls.extra_obs_dim + (4 if float(params.get("clock", 0.0)) > 0.0 else 0)

    def __init__(self, cfg: EnvConfig) -> None:
        """Options come from ``PetEnv.reset``."""
        super().__init__(cfg)
        self.options: dict[str, Any] = {}
        self._prev_full: np.ndarray | None = None

    def arrange_start(self, sim: PetSim, rng: np.random.Generator) -> np.ndarray | None:
        """Start from a banked state (scenario ``start_state``: path of an npz with qpos / qvel, e.g. a collapsed or post-gait end state); None = the env's normal start (upright / ``start_orient``)."""
        sc = self.options.get("scenario") or {}
        self._tilt_floor(sim, sc.get("plant") or {})
        path = sc.get("start_state")
        if not sc and float(self.cfg.task_params.get("train_mix", 0.0)) > 0.0:            # training: sample the start type (rev. 1 mix) and the ladder disturbances of the pilot level
            path = self._train_start(sim, rng)
        if not path:
            return None
        c = np.load(path)
        sim.reset()
        sim.data.qpos[:] = c["qpos"]
        sim.data.qvel[:] = c["qvel"]
        mujoco.mj_forward(sim.model, sim.data)
        sim._buf.clear()
        sim._last_target = sim.joint_pos().copy()
        return np.zeros(3)

    def _train_start(self, sim: PetSim, rng: np.random.Generator) -> str | None:
        """Sample a start type: upright / left / right / inverted (rolled about the long axis, settled by the env) or a banked collapsed / post-gait state (returns its path). Also draws the slope of the pilot level."""
        if self.param("nonupright_only", 0.0) > 0.0:                                     # self-righting skill: only left / right / inverted starts
            st = str(rng.choice(["left", "right", "inverted"]))
        elif self.param("upright_only", 0.0) > 0.0:                                      # ladder stage with the self-righting skill handling non-upright starts
            st = "upright"
        else:
            st = START_TYPES[int(rng.choice(len(START_TYPES), p=START_P))]
        from petctl.rl.s3 import ladder
        lv = ladder.LEVELS[str(self.cfg.task_params.get("train_level", "L2")) if isinstance(self.cfg.task_params.get("train_level", "L2"), str) else "L2"]
        self._tilt_floor(sim, {"slope_deg": float(rng.uniform(0.0, lv.slope_deg)), "slope_az_rad": float(rng.uniform(0, 2 * np.pi))})
        if st in ("left", "right", "inverted"):
            roll = {"left": np.pi / 2, "right": -np.pi / 2, "inverted": np.pi}[st]
            sim.reset()
            sim.data.qpos[3:7] = [np.cos(roll / 2), np.sin(roll / 2), 0.0, 0.0]
            sim.data.qpos[2] += 0.04
            mujoco.mj_forward(sim.model, sim.data)
            return None
        if st in ("collapsed", "postgait"):
            files = sorted(Path("data/rl/s3/bank").glob(f"{st}_*.npz")) or sorted(Path("data/rl/s3/bank").glob("postgait_*.npz"))
            if files:
                return str(files[int(rng.integers(len(files)))])
        return None

    @staticmethod
    def _tilt_floor(sim: PetSim, plant: dict) -> None:
        """Slope: rotate the floor plane about the origin by ``slope_deg`` about a horizontal axis at azimuth ``slope_az_rad`` (the robot is placed afterwards, so it settles on the slope)."""
        deg = float(plant.get("slope_deg", 0.0))
        if deg <= 0.0:
            return
        gid = int(np.flatnonzero(sim.model.geom_type == mujoco.mjtGeom.mjGEOM_PLANE)[0])
        a, az = np.radians(deg), float(plant.get("slope_az_rad", 0.0))
        ax = np.array([-np.sin(az), np.cos(az), 0.0])                              # horizontal axis perpendicular to the downhill azimuth
        sim.model.geom_quat[gid] = [np.cos(a / 2), *(np.sin(a / 2) * ax)]
        mujoco.mj_setConst(sim.model, sim.data)                                  # static geoms are precomputed: without this the contacts keep the old plane
        sim.reset()

    def reset(self, sim: PetSim, rng: np.random.Generator) -> None:
        """Pick (or read) the two command segments and start the window history."""
        sc = self.options.get("scenario")
        if sc is None and self.param("cmd_fixed", 0.0) > 0.0:                                  # 2-min overfit check: one fixed command for the whole episode
            c = [self.param("cmd_vx", 0.0), self.param("cmd_vy", 0.0), self.param("cmd_wz", 0.0)]
            sc = {"segments": [{"family": "fixed", "cmd": c}, {"family": "fixed", "cmd": c}]}
        if sc is None and str(self.cfg.task_params.get("families_new", "")):                          # curriculum: new families 50 %, rehearsal of the old ones 50 %
            new = [f for f in str(self.cfg.task_params["families_new"]).split(",") if f]
            old = [f for f in str(self.cfg.task_params.get("families_old", "")).split(",") if f]
            stop_p = float(self.cfg.task_params.get("stop_share", 0.0))
            def pick() -> str:
                if stop_p > 0.0 and rng.random() < stop_p:
                    return "stop"
                pool = new if (not old or rng.random() < 0.5) else old
                pool = [f for f in pool if f != "stop"] or ["forward"]
                w = str(self.cfg.task_params.get("family_weights", ""))                           # e.g. "back:0.7" oversamples a family inside its pool
                if w and w.split(":")[0] in pool:
                    k, v = w.split(":")
                    return k if rng.random() < float(v) else str(rng.choice([f for f in pool if f != k] or [k]))
                return str(rng.choice(pool))
            fams = [pick(), pick()]
            sc = {"segments": [{"family": f, "cmd": command_of(f, rng).tolist()} for f in fams]}
        if sc is None:
            fams = [str(rng.choice(FAMILIES, p=FAMILY_P)) for _ in range(2)]
            sc = {"segments": [{"family": f, "cmd": command_of(f, rng).tolist()} for f in fams]}
        self.scenario = sc
        self._apply_plant(sim, sc.get("plant") or {})
        self.segments = [np.asarray(s["cmd"], float) for s in sc["segments"]]
        self.seg_s = float(sc.get("seg_s", SEG_S))
        self.n = sim.p.n_modules
        self.ch = M.chords(self.n)
        self.hist: deque[tuple[np.ndarray, np.ndarray, np.ndarray]] = deque(maxlen=int(round(WINDOW_S * self.cfg.control_hz)) + 1)
        self.t = 0
        self.seg = 0
        self.h0 = self._heading(sim)
        self.mask = int(round(MASK_S * self.cfg.control_hz))
        self.last_T: float | None = None
        self.last_stop: float | None = None
        self.log: list[dict[str, Any]] = []
        self._prev_full = None
        self._push(sim)
        self._seg_rec: list[dict[str, Any]] = [{"start_com": self._com_ang(sim)[0], "h0": self.h0, "T": [], "flip_ticks": 0, "family": sc["segments"][0].get("family", "?")}]
        self.push = sc.get("push")

    # ------------------------------------------------------------------ helpers
    def _com_ang(self, sim: PetSim) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pos = sim.data.xipos[sim.m0_id:sim.m0_id + self.n]
        ang, ln = M.chord_state(pos, self.ch)
        return pos.mean(axis=0).copy(), ang, ln

    def _heading(self, sim: PetSim, prev: float | None = None) -> float:
        return M.frame_heading(sim.data.xipos[sim.m0_id:sim.m0_id + self.n], prev)

    def _push(self, sim: PetSim) -> None:
        self.hist.append(self._com_ang(sim))

    def _apply_plant(self, sim: PetSim, pl: dict) -> None:
        """Persistent plant draws of the scenario: mass scale, head mass, torque derate, joint friction, armature (floor friction, delay, noise, zeta and start temperature go through env knobs)."""
        m = sim.model
        if not pl:
            return
        m.body_mass[:] = m.body_mass * float(pl.get("mass", 1.0))
        m.body_mass[sim.m0_id] *= float(pl.get("head_mass_x", 1.0))
        m.actuator_forcerange[:] = m.actuator_forcerange * float(pl.get("derate", 1.0))
        dofs = slice(6, 6 + sim.p.n_modules - 1)
        m.dof_frictionloss[dofs] = m.dof_frictionloss[dofs] + float(pl.get("joint_friction_nm", 0.0))
        m.dof_armature[dofs] = m.dof_armature[dofs] * float(pl.get("armature_x", 1.0))

    @property
    def cmd(self) -> np.ndarray:
        """The current segment's command."""
        return self.segments[min(self.seg, len(self.segments) - 1)]

    def extra_obs(self, sim: PetSim) -> np.ndarray:
        """The command in the segment frame, scaled to about [-1, 1]."""
        c = self.cmd
        base = [c[0] / 0.15, c[1] / 0.15, c[2] / 1.0]
        if self.param("clock", 0.0) > 0.0:                                               # optional rhythm clock (locomotion ablation): two fixed frequencies
            ph = 2 * np.pi * self.t * self.dt
            base += [np.sin(0.5 * ph), np.cos(0.5 * ph), np.sin(1.0 * ph), np.cos(1.0 * ph)]
        return np.array(base, np.float32)

    # ------------------------------------------------------------------ dynamics hooks
    def pre_step(self, sim: PetSim, t_s: float) -> None:
        """Optional push during the episode (scenario ``push``: start s, duration s, body, force vector N in the world frame)."""
        p = self.push
        if p is None:
            return
        d = sim.data
        d.xfrc_applied[:] = 0.0
        if p["t"] <= t_s < p["t"] + p["dur"]:
            body = {"head": sim.m0_id, "mid": sim.m0_id + self.n // 2, "tail": sim.m0_id + self.n - 1}[p.get("body", "mid")]
            d.xfrc_applied[body, :3] = np.asarray(p["f"], float)

    def reward(self, sim: PetSim, action: np.ndarray, prev_action: np.ndarray) -> tuple[float, dict[str, float]]:
        """T of the last 1 s window in the segment frame (0 while masked); stop segments: a speed penalty only."""
        self.t += 1
        self._push(sim)
        if self.t * self.dt >= (self.seg + 1) * self.seg_s and self.seg + 1 < len(self.segments):        # segment switch: new frame, mask the first second
            self._seg_rec[-1]["end_com"] = self._com_ang(sim)[0]
            self.seg += 1
            self.h0 = self._heading(sim, self.h0)
            self._seg_rec.append({"start_com": self._com_ang(sim)[0], "h0": self.h0, "T": [], "flip_ticks": 0, "family": self.scenario["segments"][self.seg].get("family", "?")})
            self.hist.clear()
            self._push(sim)
            self.mask = int(round(MASK_S * self.cfg.control_hz))
        self.mask = max(self.mask - 1, 0)
        r, terms = 0.0, {"T": 0.0, "stop": 0.0}
        self.last_T = self.last_stop = None
        if self.mask == 0 and len(self.hist) >= 2:
            com = np.stack([h[0] for h in self.hist])
            ang = np.stack([h[1] for h in self.hist])
            ln = np.stack([h[2] for h in self.hist])
            v, yaw, countable = M.window_velocity(com, ang, ln, (len(self.hist) - 1) * self.dt, self.h0)
            e = M.window_error(v, yaw, countable, self.cmd)
            T = M.t_score(v, yaw, self.cmd, countable)
            train_T = T
            if T is not None and self.param("shaped_combined", 0.0) > 0.0 and float(np.hypot(self.cmd[0], self.cmd[1])) > 1e-6 and abs(float(self.cmd[2])) > 1e-6:
                # TRAINING-ONLY shaping for combined commands (the strict T needs both parts right, so a gait that gets one part right earns 0 and the search is flat): mean of the translation and yaw terms; the logged T / metrics stay strict
                sv, sw = max(float(np.hypot(self.cmd[0], self.cmd[1])), M.V_SCALE_MIN), max(abs(float(self.cmd[2])), M.W_SCALE_MIN)
                tv = float(np.clip(1.0 - np.hypot(v[0] - self.cmd[0], v[1] - self.cmd[1]) / sv, -1.0, 1.0))
                tw = float(np.clip(1.0 - (abs(yaw - self.cmd[2]) / sw if countable else 1.0), -1.0, 1.0))
                train_T = 0.5 * (tv + tw)
            if T is None:
                self.last_stop = M.stop_score(v, yaw, countable)
                terms["stop"] = -e                                         # rev. 1: cost only, r = -e on stop segments
            else:
                self.last_T = T
                terms["T"] = train_T
            r = terms["T"] + terms["stop"]
        self.log.append({"seg": self.seg, "T": self.last_T, "stop": self.last_stop})
        rec = self._seg_rec[-1]
        if self.last_T is not None:
            rec["T"].append(self.last_T)
        rec["flip_ticks"] += int(float(sim.data.site_xmat[sim.imu_id].reshape(3, 3)[2, 2]) < 0.2)
        return r, terms

    def metrics(self, sim: PetSim) -> dict[str, float]:
        """Per-episode diagnostics for the episode log (reviewer finding: the log must show per-segment T, the net displacement in the segment frame, yaw and flips, to expose sawtooth / roll / drift exploits)."""
        out: dict[str, float] = {}
        for i, rec in enumerate(self._seg_rec):
            end = rec.get("end_com", self._com_ang(sim)[0])
            d = (end - rec["start_com"])[:2]
            c, s_ = np.cos(-rec["h0"]), np.sin(-rec["h0"])
            out[f"seg{i}_T"] = float(np.mean(rec["T"])) if rec["T"] else 0.0
            out[f"seg{i}_dx"], out[f"seg{i}_dy"] = float(c * d[0] - s_ * d[1]), float(s_ * d[0] + c * d[1])
            out[f"seg{i}_flip_ticks"] = float(rec["flip_ticks"])
            out[f"seg{i}_cmd_vx"], out[f"seg{i}_cmd_vy"], out[f"seg{i}_cmd_wz"] = (float(x) for x in self.segments[min(i, len(self.segments) - 1)])
        ts = [v for k, v in out.items() if k.endswith("_T")]
        out["distance"] = float(np.mean(ts)) if ts else 0.0                              # the watchdog's task metric (mean per-segment T): without it the metric read 0 and 'return up, metric flat' stopped good runs
        return out

    @property
    def dt(self) -> float:
        """Control tick (s)."""
        return 1.0 / self.cfg.control_hz

    def reward_extra(self, sim: PetSim, a_full: np.ndarray, prev_action: np.ndarray, st: dict[str, Any]) -> dict[str, float]:
        """Homeostasis: bus mean / peak, T_coil, action rate (same definitions and weights as S2)."""
        out = {"bus_mean": -W_BUS_MEAN * max(st["bus_mean_2s"] - BUS_MEAN_A, 0.0) ** 2, "bus_peak": -W_BUS_PEAK * max(st["bus_tick"] - BUS_PEAK_A, 0.0) ** 2}
        if st["temp"] is not None:
            out["tcoil"] = -W_TCOIL * (max(float(np.max(st["temp"])) - T_KNEE_C, 0.0) / 10.0) ** 2
        prev = self._prev_full if self._prev_full is not None else np.zeros_like(a_full)
        out["action_rate"] = -W_RATE * float(np.mean((np.asarray(a_full) - prev) ** 2))
        self._prev_full = np.asarray(a_full, float).copy()
        return out
