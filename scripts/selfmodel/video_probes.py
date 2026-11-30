"""Video: the exploration probes on each object class (extended curl range). Overhead-oblique camera on the object; caption = object, probe, time, the robot's loudest tracking error (what it feels)
and the TRUE number of modules touching (privileged, for the viewer).   docs/media/edge_sensing/probes/probes_<tag>.mp4
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ.setdefault("PROBE_RANGE", "ext")
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_sim as P  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

ALL = {"wall": 4101, "wide_block": 4102, "box_small": 4103, "pole": 4104, "cyl_small": 4105, "cyl_large": 4106}
SEEDS = {c: ALL[c] for c in (sys.argv[2].split(",") if len(sys.argv) > 2 else ALL)}
PLAN = (("scan",), ("wrap",))


def main() -> None:
    tag = sys.argv[1] if len(sys.argv) > 1 else "ext"
    out = Path(f"docs/media/edge_sensing/probes/probes_{tag}.mp4")
    W, H = 1280, 720
    vw = VideoWriter(out, (W, H), 20)
    for cls, seed in SEEDS.items():
        rng = np.random.default_rng(seed)
        obs, walls, info = P.make_object(cls, rng)
        start = P.start_pose(cls, info, rng)
        sc = P.ProbeScene(0, obs=obs, walls=walls)
        m = sc.sim.model
        m.vis.global_.offwidth, m.vis.global_.offheight = W, H
        rend = mujoco.Renderer(m, height=H, width=W)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0, 0, 0.04]
        cam.distance, cam.azimuth, cam.elevation = 0.95 if cls not in ("wall", "wide_block") else 1.3, 90.0, -58.0
        opt = mujoco.MjvOption(); opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
        for (probe,) in PLAN:
            n = {"i": 0}

            def cb(scene, label, _p=probe, _n=n, _r=rend, _c=cam, _o=opt, _cls=cls):
                _n["i"] += 1
                d = scene.sim.data
                err = float(np.abs(scene.env.last_tgt - scene.sim.joint_pos()).max()) if label in ("slide",) else 0.0
                _r.update_scene(d, camera=_c, scene_option=_o)
                n_c = scene.contacts()[0]
                cap = (f"Exploration probes | object: {_cls.replace('_', ' ')} | probe: {_p} ({'curl-scan: sweep the whole-body bend left and right and feel where it is resisted' if _p == 'scan' else 'wrap: curl toward each side until a joint feels resistance, then conform'}) | "
                       f"TRUE modules touching: {n_c} | t = {_n['i'] * 0.05:4.1f} s")
                vw.write(burn_caption_wrapped(np.array(_r.render(), copy=True), cap))
            r = sc.trial(probe, start, seed, frame_cb=cb)
            if r is None:
                print("no first contact:", cls, probe, flush=True)
        rend.close()
        print("done", cls, flush=True)
    vw.close()
    print(out)


if __name__ == "__main__":
    main()
