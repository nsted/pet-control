"""Video: contour following (obstacle circumnavigation). The learned recurrent policy (data/selfmodel/contour_rnn2_fixed.json; inputs: per-module contact mask, contact point and force, heading change, time since contact; it picks
one of 8 gaits every 0.5 s) on cylinders of radius 6 / 12 / 18 cm, each clip the BEST of 12 fresh starts by swept angle (the run's best output, 45 s), then a HAND-BUILT contact state machine (arc gaits, balanced timings) on the
same start as the 12 cm clip for contrast (30 s). Caption: policy, radius, angle swept around the cylinder so far, current gait, TRUE contact (privileged; the policy uses the simulator's contact mask: an upper bound on the
proprioceptive detector). docs/media/edge_sensing/contour/contour_following.mp4
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contour_rnn2 as C  # noqa: E402
from obstacle_sim_r7 import ObstacleSceneR7  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

DT = 0.05
OUT = Path("docs/media/edge_sensing/contour/contour_following.mp4")
RADII = (0.06, 0.12, 0.18)


def start(sc, r: float, seed: int):
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    phi = float(rng.uniform(0, 2 * math.pi)); rr = r + 0.10
    hd = phi + math.pi + math.radians(40.0 + float(rng.uniform(-8, 8)))
    d.qpos[0], d.qpos[1] = rr * math.cos(phi) - 0.095 * math.cos(hd), rr * math.sin(phi) - 0.095 * math.sin(hd)
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())
    for _ in range(int(10.0 / DT)):
        sim.step(g.step_named("forward"), DT)
        if sc.contacts()[0] >= 1:
            return True
    return False


def render_clip(vw, sc, r, seed, policy: str, w=None, seconds=45.0, W=1280, H=720):
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    m = sim.model
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    rend = mujoco.Renderer(m, height=H, width=W)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.0, 0.0, 0.03]; cam.distance, cam.elevation, cam.azimuth = (2.0 if r < 0.15 else 2.3), -62.0, 90.0
    if not start(sc, r, seed):
        rend.close(); return
    ang0 = math.atan2(d.xipos[sim.m0_id][1], d.xipos[sim.m0_id][0])
    ang_prev, swept = ang0, 0.0
    if w is not None:
        Wi, Wh, b, Wo, bo = C.unpack(np.asarray(w, float))
    h, name, last_c = np.zeros(C.NH), "forward", 0
    fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; hd0 = math.atan2(fwd0[1], fwd0[0])
    t_in, mode_c = 0.0, True
    side = 1.0
    if policy == "hand":
        from retreat_search import bearing_side
        side = bearing_side(sc)
    for i in range(int(seconds / DT)):
        c = sc.contacts()
        if policy == "rnn":
            if i % C.HOLD == 0:
                o = np.zeros(C.NI)
                o[:11] = c[1].astype(float)
                if c[0] > 0:
                    pt = np.asarray(c[2], float); o[11], o[12] = np.clip(pt[0] / 0.3, -1, 1), np.clip(pt[1] / 0.3, -1, 1)
                o[13] = 1.0 if c[0] > 0 else 0.0
                o[14:25] = np.clip(np.asarray(c[4], float) / 5.0, 0, 1)
                fwd = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]
                dh = math.atan2(fwd[1], fwd[0]) - hd0
                o[25], o[26], o[27] = math.sin(dh), math.cos(dh), min(i - last_c, 200) / 100.0
                if c[0] > 0:
                    last_c = i
                h = np.tanh(Wi @ o + Wh @ h + b)
                name = C.ACTIONS[int(np.argmax(Wo @ h + bo))]
        else:                                                               # hand-built: in contact [forward 1.0 s, arc away 0.8 s], free [forward 1.0 s, arc toward 0.8 s]
            cc = c[0] > 0
            if cc != mode_c:
                mode_c, t_in = cc, 0.0
            away, toward = ("arc_right" if side > 0 else "arc_left"), ("arc_left" if side > 0 else "arc_right")
            name = "forward" if (t_in % 1.8) < 1.0 else (away if cc else toward)
            t_in += DT
        sim.step(g.step_named(name), DT)
        hp = d.xipos[sim.m0_id]
        ang = math.atan2(hp[1], hp[0]); swept += math.atan2(math.sin(ang - ang_prev), math.cos(ang - ang_prev)); ang_prev = ang
        rend.update_scene(d, camera=cam)
        cap = (f"Contour following around a cylinder, radius {r * 100:.0f} cm | policy: {'LEARNED recurrent policy (best of 12 starts)' if policy == 'rnn' else 'HAND-BUILT contact state machine (same start)'} | gait: {name} | "
               f"touching (true contact): {'YES' if c[0] > 0 else 'no'} | swept around the cylinder: {abs(math.degrees(swept)):4.0f} deg ({abs(math.degrees(swept)) / 360:.2f} laps) | t = {(i + 1) * DT:4.1f} s")
        vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
    rend.close()


def main() -> None:
    w = json.loads(Path("data/selfmodel/contour_rnn2_fixed.json").read_text())["best"]
    vw = VideoWriter(OUT, (1280, 720), 20)
    scenes = {}
    best12 = None
    for r in RADII:
        sc = ObstacleSceneR7(0, obs=(("cyl", 0.0, 0.0, 0.0, r, r),), walls=())
        sc.gaits = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
        C._C.clear(); C._C[r] = sc
        cands = [(abs(x["swept_deg"]), 910000 + 31 * k) for k in range(12) if (x := C.run((r, 910000 + 31 * k, w))) is not None]
        seed = max(cands)[1]
        print(f"CONTOUR best start for r = {r}: seed {seed}, swept {max(cands)[0]:.0f} deg", flush=True)
        render_clip(vw, sc, r, seed, "rnn", w, seconds=45.0)
        if r == 0.12:
            best12 = (sc, seed)
    sc, seed = best12
    render_clip(vw, sc, 0.12, seed, "hand", None, seconds=30.0)
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
