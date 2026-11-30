"""Video: escaping a ledge from rest with 1-2 modules over the edge. For each resting roll (0 / 120 / 240 deg) the SAME placement is played twice: the library gait 'turn right' and the gait searched for that roll.
Placements are picked where the searched gait rescues and the library gait does not (stated in the caption). Rescued = no fall, nothing beyond the edge, head >= 3 cm inside after 4 s.
docs/media/edge_sensing/ledge_escape/ledge_escape_by_roll.mp4
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import edge_rest_test as E  # noqa: E402
import ledge_escape_search as L  # noqa: E402

from petctl.rl.cpg import CPG  # noqa: E402
from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

OUT = Path("docs/media/edge_sensing/ledge_escape/ledge_escape_by_roll.mp4")
DT = L.DT


def play(params, seed: int, roll: float, title: str, vw, rend, cam, note: str) -> None:
    s, rng = E.sim(), np.random.default_rng(seed)
    d = s.data
    s.model.geom_friction[E._S["obs"], 0] = E._S["mu0"] * rng.uniform(0.9, 1.3)
    for _ in range(30):
        k, yaw = int(rng.integers(1, 3)), float(rng.uniform(-math.pi, math.pi))
        if L.place(s, k, roll, yaw):
            break
    s.step(np.zeros(E.NJ), 1.0)
    cpg = CPG(E.NJ, smooth_hz=0.0); cpg.reset(np.asarray(params, float), 0.0)
    prev = s.joint_pos().copy()
    fell, n = False, 0

    def frame(msg: str) -> None:
        cam.lookat[:] = [E.HALF - 0.1, d.xipos[s.m0_id][1], E.H]
        rend.update_scene(d, camera=cam)
        cap = f"Escaping a ledge from rest | resting roll {int(roll)} deg, {k} module{'s' if k > 1 else ''} beyond the edge | {title} | {msg} | {note}"
        vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
    for i in range(int(4.0 / DT)):
        tgt = cpg.step(DT, np.asarray(params, float))
        tgt = prev + np.clip(tgt - prev, -L.RATE * DT, L.RATE * DT); prev = tgt
        s.step(tgt, DT)
        p = E.positions(s)
        frame(f"t = {(i + 1) * DT:3.1f} s")
        if p[:, 2].min() < E.H - 0.08:
            fell = True
            break
    p = E.positions(s)
    over = int(((np.abs(p[:, 0]) > E.HALF) | (np.abs(p[:, 1]) > E.HALF)).sum())
    ok = (not fell) and over == 0 and (E.HALF - max(abs(p[0, 0]), abs(p[0, 1]))) >= 0.03
    for _ in range(25):
        frame("RESULT: " + ("RESCUED" if ok else ("FELL" if fell else f"stuck, {over} module(s) still beyond the edge")))


def main() -> None:
    byroll = json.loads(Path("data/selfmodel/ledge_escape_by_roll.json").read_text())
    lib = list(L.R7.table["turn_right"]["params"])
    W, H = 1280, 720
    s = E.sim()
    s.model.vis.global_.offwidth, s.model.vis.global_.offheight = W, H
    rend = mujoco.Renderer(s.model, height=H, width=W)
    cam = mujoco.MjvCamera(); cam.distance, cam.azimuth, cam.elevation = 1.05, 90.0, -22.0
    vw = VideoWriter(OUT, (W, H), 20)
    for roll in (0, 120, 240):
        mine = byroll[str(roll)]["params"]
        pick = None
        for i in range(120):
            sd = 90_000 + 13 * i
            a, b = L.episode((mine, sd, float(roll))), L.episode((lib, sd, float(roll)))
            if a.get("ok") and b.get("ok") and a["rescued"] and not b["rescued"]:
                pick = sd; break
        if pick is None:
            continue
        note = "placement picked: the searched gait rescues, the library gait does not"
        play(lib, pick, float(roll), "LIBRARY gait: turn right", vw, rend, cam, note)
        play(mine, pick, float(roll), f"SEARCHED escape gait for roll {roll}", vw, rend, cam, note)
    rend.close(); vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
