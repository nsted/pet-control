"""Video: learning to back away. The same obstacle contact replayed under three policies (keep going, reverse 2 s, the searched retreat), one clip each, on episodes picked as stated in the caption
(some where the searched retreat succeeds and the others fail, one where all fail). docs/media/edge_sensing/retreat/retreat_comparison.mp4   (needs data/selfmodel/retreat_search_v3.json; success = after back-off and turn the head is >= 0.20 m from the object and faces away, not touching)
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import retreat_search as R  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/retreat/retreat_comparison.mp4")
DT = 0.05


def play(lay: int, seed: int, theta: list[float], title: str, vw: VideoWriter, rend, cam, opt, note: str) -> dict | None:
    """Same logic as retreat_search.episode, rendering every tick."""
    sc = R._C.get(lay) or R.ObstacleSceneR7(lay)
    R._C.clear(); R._C[lay] = sc
    t_rev, rev_scale, turn_rate, t_turn = theta
    rng = np.random.default_rng(seed)
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    sim.reset()
    sim.model.geom_friction[sc.floor_geoms, 0] = sc.floor_mu0 * float(rng.uniform(0.9, 1.3))
    o = sc.obs[int(rng.integers(0, len(sc.obs)))]
    phi = float(rng.uniform(0, 2 * math.pi))
    r = max(o[4], o[5]) + 0.18
    x, y = o[1] + r * math.cos(phi), o[2] + r * math.sin(phi)
    hd = phi + math.pi + math.radians(float(rng.uniform(-15, 15)))
    d.qpos[0], d.qpos[1] = x, y
    d.qpos[3:7] = [math.cos(hd / 2), 0.0, 0.0, math.sin(hd / 2)]
    sim.step(np.zeros(sc.nj), 0.8)
    g.reset(sim.joint_pos())
    n = {"i": 0}

    def frame(phase: str) -> None:
        n["i"] += 1
        cam.lookat[:] = d.subtree_com[1]
        rend.update_scene(d, camera=cam, scene_option=opt)
        cap = f"Learning to back away | policy: {title} | phase: {phase} | TRUE modules touching: {sc.contacts()[0]} | {note} | t = {n['i'] * DT:4.1f} s"
        vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
    fwd = np.array([0.14, 0.0, 0.0])
    for _ in range(int(8.0 / DT)):
        sim.step(g.step(fwd), DT); frame("approach")
        if sc.contacts()[0] >= 1:
            break
    else:
        return None
    side = R.bearing_side(sc)
    seq = [("reverse", np.array([-0.14 * rev_scale, 0.0, 0.0]), t_rev), ("turn away", np.array([0.0, 0.0, -side * turn_rate]), t_turn), ("walk on", fwd, 6.0)]
    contact = []
    for name, cmd, dur in seq[:2]:
        for _ in range(int(round(dur / DT))):
            sim.step(g.step(cmd), DT)
            contact.append(sc.contacts()[0] > 0); frame(name)
    head = d.xipos[sim.m0_id][:2]
    dist = float(np.hypot(head[0] - o[1], head[1] - o[2]) - max(o[4], o[5]))
    h = d.xmat[sim.m0_id].reshape(3, 3)[:, 0][:2]
    to_obj = np.array([o[1], o[2]]) - head
    ang = math.degrees(math.acos(float(np.clip(h @ to_obj / (np.linalg.norm(h) * np.linalg.norm(to_obj) + 1e-9), -1, 1))))
    ok = dist >= 0.20 and ang > 100.0 and not contact[-1]
    for _ in range(40):
        frame(f"RESULT: {'SUCCESS' if ok else 'FAILED'} (distance {100 * dist:.0f} cm, facing {ang:.0f} deg from the object)")
    return {"success": ok}


def main() -> None:
    res = json.loads(Path("data/selfmodel/retreat_search_v3.json").read_text())
    best = res["best_theta"]
    pols = [("keep going", [0.0, 0.5, 0.0, 0.0]), ("reverse 2 s", [2.0, 0.6, 0.0, 0.0]), ("searched retreat", best)]
    # pick seeds by trying episodes (not shown): searched succeeds & keep going fails (2), all fail (1)
    picks, tried = {"contrast": [], "allfail": []}, 0
    with __import__("multiprocessing").get_context("spawn").Pool(4) as pool:
        for k in range(60):
            lay, seed = R.LAYOUTS[k % len(R.LAYOUTS)], 9000 + 13 * k
            out = [pool.apply(R.episode, ((lay, seed, th),)) for _, th in pols]
            if any(o is None for o in out):
                continue
            s = [o["success"] for o in out]
            if s[2] and not s[0] and len(picks["contrast"]) < 2:
                picks["contrast"].append((lay, seed))
            elif not any(s) and len(picks["allfail"]) < 1:
                picks["allfail"].append((lay, seed))
            if len(picks["contrast"]) >= 2 and picks["allfail"]:
                break
    print("picked", picks, flush=True)
    W, H = 1280, 720
    vw = VideoWriter(OUT, (W, H), 20)
    for kind, lst in picks.items():
        for lay, seed in lst:
            sc = R.ObstacleSceneR7(lay)
            m = sc.sim.model
            m.vis.global_.offwidth, m.vis.global_.offheight = W, H
            rend = mujoco.Renderer(m, height=H, width=W)
            cam = mujoco.MjvCamera(); cam.distance, cam.azimuth, cam.elevation = 1.4, 120.0, -55.0
            opt = mujoco.MjvOption(); opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
            note = "episode picked: searched retreat succeeds, keep-going fails" if kind == "contrast" else "episode picked: every policy fails"
            for title, th in pols:
                R._C.clear(); R._C[lay] = sc
                play(lay, seed, th, title, vw, rend, cam, opt, note)
            rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
