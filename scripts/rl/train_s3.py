"""DEV pilot driver for S3 (loco_cmd, joint-target deltas + kp action, asymmetric PPO). Start ONLY through scripts/rl/launch_run.py:

    python scripts/rl/launch_run.py pilot --steps 1500000 -- python scripts/rl/train_s3.py --steps 1500000 --out data/rl/s3_dev_pilot1

DEV: unfrozen task and suite; rev. 1 reward; training start mix (upright / sides / inverted / banked collapsed + post-gait) and slope from the L2 ladder, env DR scale 0.5. ent_coef 0, log_std init -1 clamped to [-3, -1] (delta_kp mode).
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path

from petctl.rl.config import EnvConfig
from petctl.rl.train import train

TP = {"mit_frame": 1.0, "thermal": 1.0, "action_unbounded": 1.0, "bus_model": 1.0, "bus_motor": 1.0, "bus_clamp": 0.0, "reply_dr": 1.0, "train_mix": 1.0, "train_level": "L2"}


FWD, LAT, TURN, COMB = "forward,back", "left,right", "turn_left,turn_right", "combined"
STAGES = {"a": (FWD, ""), "b": (LAT, FWD), "c": (TURN, f"{FWD},{LAT}"), "d": (f"combined_left,combined_right", f"{FWD},{LAT},{TURN}")}      # stage -> (new families, rehearsal families), STAGE_3 curriculum (METHOD_REVIEWS 2026-11-28)


def main() -> int:
    """CLI entry point."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=1_500_000)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--n-envs", type=int, default=10)
    ap.add_argument("--orient", type=float, default=0.0, help="start_orient knob: 0 upright, 1 inverted, 2/3 sides, 4 random roll")
    ap.add_argument("--fixed-kp", type=float, default=0.0, help="freeze the stiffness (kp ablation); 0 = the policy controls kp")
    ap.add_argument("--no-asym", action="store_true")
    ap.add_argument("--hist", type=int, default=10, help="stacked sensor history ticks (S1 1.5)")
    ap.add_argument("--clock", action="store_true", help="arm B: sin/cos clock at 0.5 and 1.0 Hz")
    ap.add_argument("--init-from", type=Path, default=None)
    ap.add_argument("--family-weights", default="", help="e.g. back:0.7 (oversample inside the new-family pool)")
    ap.add_argument("--cmd", default=None, help="fixed command vx,vy,wz for the overfit mode (default 0.1,0,0)")
    ap.add_argument("--task", default="loco_cmd", choices=("loco_cmd", "joint_track", "right_up"), help="joint_track = body-schema pretraining (per-joint position / velocity / load tracking)")
    ap.add_argument("--stage", default=None, choices=list(STAGES) + ["e", "f"], help="curriculum stage (S3a..S3f): a-d families nominal upright; e = all families + start mix, nominal plant; f = e + ladder L1 plant, slope, pushes")
    ap.add_argument("--overfit", action="store_true", help="2-minute overfit check: one command (forward 0.1 m/s), upright, nominal plant, no start mix")
    a = ap.parse_args()
    tp = {**TP, "sensor_hist": float(a.hist), **({"clock": 1.0} if a.clock else {}), "start_orient": a.orient, **({"fixed_kp": a.fixed_kp} if a.fixed_kp > 0 else {})}
    if a.overfit:
        tp = {**tp, **({"shaped_combined": 1.0} if a.cmd and float(a.cmd.split(",")[0]) != 0 and float(a.cmd.split(",")[2]) != 0 else {}), "train_mix": 0.0, "plant_nominal": 1.0, "cmd_fixed": 1.0, "cmd_vx": float(a.cmd.split(",")[0]) if a.cmd else 0.1, "cmd_vy": float(a.cmd.split(",")[1]) if a.cmd else 0.0, "cmd_wz": float(a.cmd.split(",")[2]) if a.cmd else 0.0, "start_orient": 0.0}
    if a.stage in ("e", "f"):
        allf = "forward,back,left,right,turn_left,turn_right"          # combined (forward + turn) is NOT in the mix: its expert plateaued at T 0.21 / 0.04 (S3d, 2026-11-29)
        tp = {**tp, "train_mix": 1.0, "train_level": "L1" if a.stage == "f" else "L0", "plant_nominal": 1.0 if a.stage == "e" else 0.0, **({"upright_only": 1.0} if a.stage == "f" else {}), "families_new": allf, "families_old": "", "stop_share": 0.10}
    elif a.stage:
        new, old = STAGES[a.stage]
        tp = {**tp, "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0, "families_new": new, "families_old": old, **({"family_weights": a.family_weights} if a.family_weights else {}), **({"stop_share": 0.10} if a.stage == "d" else {})}
    if a.task == "joint_track":
        tp = {k: v for k, v in tp.items() if k not in ("clock", "train_mix", "train_level")} | {"plant_nominal": 1.0, "start_orient": 0.0}
    if a.task == "right_up":
        tp = {**tp, "train_mix": 1.0, "nonupright_only": 1.0, "train_level": "L0", "cmd_fixed": 1.0, "cmd_vx": 0.0, "cmd_vy": 0.0, "cmd_wz": 0.0, "plant_nominal": 1.0}
    cfg = EnvConfig(task=a.task, n_modules=11, episode_s=20.0, action_mode="delta_kp", history=10, task_params=tp, seed=a.seed)
    cfg.dr.scale = 0.0 if (a.overfit or (a.stage and a.stage != "f") or a.task == "joint_track") else 0.5
    ft = a.stage in ("e", "f")                                                        # fine-tuning a good student: low action noise (std 0.14 rad, not 0.37) and a low learning rate, else PPO destroys it
    if ft:
        os.environ.setdefault("PETCTL_LR", "1e-4")
    train(cfg, a.steps, a.n_envs, a.out, seed=a.seed, ent_coef=0.0, video=False, asymmetric=not a.no_asym, log_std_init=-2.0 if ft else -1.0, init_from=a.init_from)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
