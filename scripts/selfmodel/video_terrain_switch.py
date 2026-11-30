"""Video: gait switching on a MIXED arena (flat patches and hills). Same arena twice: (1) the library forward gait fixed, (2) the SENSED switch (proprioceptive terrain sensor, hysteresis 0.6 / 0.4). Caption: policy, running gait,
the robot's smoothed hill estimate (proprioception only), the TRUE local terrain (privileged, for the viewer), distance along the start heading. docs/media/edge_sensing/terrain/terrain_switch.mp4
"""

from __future__ import annotations

import glob
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import terrain_switch as TS  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402
from terrain_sense import Feat  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402
from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402
from petctl.sim.terrain import generate_terrain  # noqa: E402

DT = 0.05
OUT = Path("docs/media/edge_sensing/terrain/terrain_switch.mp4")
SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 40000


def main() -> None:
    ck = torch.load("data/selfmodel/terrain_sensor_spec.pt", weights_only=False)
    mu, sd = ck["mu"], ck["sd"]
    net = torch.nn.Sequential(torch.nn.Linear(len(mu), 128), torch.nn.ReLU(), torch.nn.Linear(128, 128), torch.nn.ReLU(), torch.nn.Linear(128, 1)); net.load_state_dict(ck["state"])
    p_hill = json.loads(Path("data/selfmodel/terrain_gait_forward_spec.json").read_text())["params"]
    p_lib = max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"]
    g = R7Gaits(["data/rl/gait_search/r7"])
    g.table["lib"] = {"params": np.array(p_lib, float), "v": np.zeros(3), "score": 0.0}
    g.table["hill"] = {"params": np.array(p_hill, float), "v": np.zeros(3), "score": 0.0}
    sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=generate_terrain(0.0, 0, rolling=True)))
    m, d = sim.model, sim.data
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    ld = np.array([-0.9, 0.15, -0.45]); m.light_dir[0] = ld / np.linalg.norm(ld)
    m.vis.headlight.ambient[:] = 0.25
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation = 2.8, -30.0
    vw = VideoWriter(OUT, (W, H), 20)
    terr, w = TS.mixed_terrain(SEED)
    for policy in ("library", "sensed"):
        sim.set_terrain(terr)
        rend = mujoco.Renderer(m, height=H, width=W)                      # AFTER the terrain is written (the heightfield is uploaded at creation)
        sim.step(np.zeros(10), 0.8); g.reset(sim.joint_pos())
        com0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
        fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
        cam.azimuth = math.degrees(math.atan2(fwd0[1], fwd0[0])) + 140.0
        feat, prev_tgt, hill_gait, prob = Feat(), sim.joint_pos().copy(), False, 0.0
        for i in range(int(TS.SECONDS / DT)):
            com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
            wm = TS.mask_at(w, com[0], com[1])
            tau, q, qd = sim.joint_torque().copy(), sim.joint_pos().copy(), sim.joint_vel().copy()
            up = d.site_xmat[sim.imu_id].reshape(3, 3)[2, :].copy(); gyro = d.sensor("gyro").data.copy()
            f = feat(tau, prev_tgt - q, qd, up, gyro, np.array([math.sin(g.phase), math.cos(g.phase)]), hill_gait)
            with torch.no_grad():
                p_now = float(torch.sigmoid(net(torch.tensor(((f - mu) / sd)[None], dtype=torch.float32))))
            prob = 0.9 * prob + 0.1 * p_now if i else p_now
            if policy == "sensed":
                if not hill_gait and prob > 0.6:
                    hill_gait = True
                elif hill_gait and prob < 0.4:
                    hill_gait = False
            prev_tgt = g.step_named("hill" if hill_gait else "lib")
            sim.step(prev_tgt, DT)
            cam.lookat[:] = com
            rend.update_scene(d, camera=cam)
            along = float((com - com0)[:2] @ fwd0) * 100
            cap = (f"Mixed terrain (flat patches and hills) | policy: {'LIBRARY forward gait, fixed' if policy == 'library' else 'SENSED SWITCH between the library gait and the hill gait'} | running: "
                   f"{'HILL gait' if hill_gait else 'library gait'} | robot's hill estimate (from its own body signals): {prob:.2f} | true terrain here: {'HILLS' if wm > 0.5 else 'flat'} | "
                   f"along the start heading: {along:+.0f} cm | t = {(i + 1) * DT:4.1f} s")
            vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
        rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
