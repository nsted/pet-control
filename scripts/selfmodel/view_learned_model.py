"""Render ONLY the learned body model (no simulator, no meshes): skeleton, learned joint axes, module frames, and the equivalent inertia box implied by the learned inertia.

    python scripts/selfmodel/view_learned_model.py data/selfmodel/runs/<date>_ident1
Outputs in docs/media/self_model/<profile>/<run>/: learned_model_only.mp4 (the model moving through a held-out episode, head frame, length-scale gauge removed),
learned_vs_truth.png (aligned model vs the true skeleton), equivalent_box.png. The translucent boxes are NOT a learned surface: they are the box with the same three inertias.
"""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from petctl.selfmodel.ident import FloatingChain, similarity_align  # noqa: E402
from petctl.selfmodel.logger import load_shards  # noqa: E402
from petctl.selfmodel.render import MEDIA_ROOT  # noqa: E402
from petctl.selfmodel.runs import RUNS_DIR  # noqa: E402
from petctl.selfmodel.splits import split_episodes  # noqa: E402
from petctl.sim.model_builder import BOX_HALF  # noqa: E402

CMAP = plt.get_cmap("turbo")


def equivalent_box(inertia: np.ndarray) -> np.ndarray:
    """Half-extents (m) along the module x, y, z axes of the uniform box with per-unit-mass inertia diag(I)."""
    return np.sqrt(np.clip(1.5 * np.array([inertia[1] + inertia[2] - inertia[0], inertia[0] + inertia[2] - inertia[1], inertia[0] + inertia[1] - inertia[2]]), 1e-12, None))


def box_faces(c: np.ndarray, R: np.ndarray, h: np.ndarray) -> list[np.ndarray]:
    """Six quads of the box centred at ``c`` with axes ``R`` (columns) and half-extents ``h``."""
    v = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h
    w = c + v @ R.T
    idx = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [w[list(i)] for i in idx]


def draw_model(ax, p, R, a, o, half, alpha=0.30, lw=1.0, frames=True, axes_len=0.045, color=None) -> None:
    """Draw one pose of the learned model on a 3D axis."""
    n = len(p)
    for k in range(n):
        col = CMAP(k / (n - 1)) if color is None else color
        ax.add_collection3d(Poly3DCollection(box_faces(p[k], R[k], half), facecolor=col, edgecolor=(0, 0, 0, 0.25), alpha=alpha, linewidths=0.4))
        ax.scatter(*p[k], color=col, s=26, depthshade=False)
        if frames:
            for j, c in enumerate(("#d33", "#2a2", "#33d")):
                ax.plot(*zip(p[k], p[k] + 0.03 * R[k][:, j]), color=c, lw=lw)
    for k in range(n - 1):
        ax.plot(*zip(p[k], o[k], p[k + 1]), color="#666", lw=lw + 0.4)
        ax.plot(*zip(o[k] - axes_len * a[k], o[k] + axes_len * a[k]), color="#e0115f", lw=lw + 1.6)


def display_pivots(p: np.ndarray, o: np.ndarray, a: np.ndarray) -> np.ndarray:
    """A joint axis is a LINE: the data cannot fix where along it the pivot sits. Show the point of the line nearest the midpoint of the two modules it joins."""
    mid = 0.5 * (p[..., :-1, :] + p[..., 1:, :])
    return o + a * ((mid - o) * a).sum(-1, keepdims=True)


def style_axes(ax, lim, az, el=24, centre=(0.0, 0.0, 0.0)) -> None:
    cx, cy, cz = centre
    ax.set_xlim(cx - lim, cx + lim); ax.set_ylim(cy - lim, cy + lim); ax.set_zlim(cz - lim, cz + lim)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az)
    ax.set_axis_off()


def main() -> None:
    """Render the three outputs."""
    import sys
    run = Path(sys.argv[1])
    man = json.loads((run / "manifest.json").read_text())
    res = json.loads((run / "results.json").read_text())["score_vs_truth"]
    s = res["scale"]
    m = FloatingChain(0)
    m.load_state_dict(torch.load(run / "model.pt")["state"])
    inertia = np.exp(m.log_inertia.detach().numpy()) * s ** 2
    half = equivalent_box(inertia)
    d = load_shards(RUNS_DIR / man["depends_on"][0])
    sp = split_episodes(d["mode"], man["seed"])
    out = MEDIA_ROOT / man["plant_profile"] / run.name
    out.mkdir(parents=True, exist_ok=True)
    ho = sp["heldout"][0]
    q_ep = torch.from_numpy(d["obs"][ho][3:, :10])
    truth_ep = d["pose"][ho][3:]

    def kin(q):
        with torch.no_grad():
            k = m.chain.kinematics(q)
        return {key: v.numpy() for key, v in k.items()}

    # ---- video: model only, head frame, scale gauge removed
    K = kin(q_ep)
    P = K["p"] * s
    O = display_pivots(P, K["o"] * s, K["a"])
    cen = P.mean(1)
    lim = float(np.abs(P - cen[:, None]).max()) * 1.15
    W, H = 1280, 720
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0.0, 0.0, 0.66, 0.94], projection="3d")
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{W}x{H}", "-r", "20", "-i", "-", "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                           str(out / "learned_model_only.mp4")], stdin=subprocess.PIPE)
    legend = ("THE LEARNED BODY MODEL ONLY\n(no simulator, no meshes)\n\nlearned with NO pose labels: from\njoint angles/rates and the tail gyro,\nassuming zero total angular momentum\n\n"
              "dots      module centres of mass\ngrey      learned links between them\npink bars learned joint axes\nR/G/B     learned module frames\nboxes     NOT a learned surface:\n          the box with the same 3\n          inertias the model learned\n\n"
              f"equivalent box half-extents (cm)\n  learned {half[0] * 100:.1f} x {half[1] * 100:.1f} x {half[2] * 100:.1f}\n  sim box {BOX_HALF[0] * 100:.1f} x {BOX_HALF[1] * 100:.1f} x {BOX_HALF[2] * 100:.1f}\n\n"
              "head frame, orbiting camera;\nlength scale fixed from the known\nbody size (the gyro cannot see\nabsolute length)")
    txt = fig.text(0.665, 0.5, legend, va="center", ha="left", family="monospace", fontsize=8.2)
    title = fig.text(0.02, 0.965, "", fontsize=11, weight="bold", va="center")
    for t in range(len(q_ep)):
        ax.clear()
        draw_model(ax, P[t], K["R"][t], K["a"][t], O[t], half)
        style_axes(ax, lim, 130 + 0.35 * t, centre=cen[t])
        title.set_text(f"learned body model | held-out motion | t = {t / 20:4.1f} s")
        fig.canvas.draw()
        ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
    for _ in range(40):
        ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
    ff.stdin.close(); ff.wait()
    plt.close(fig)

    # ---- comparison image: aligned model vs the true skeleton on six held-out poses
    qv = torch.from_numpy(d["obs"][sp["val"]][:, 3:, :10].reshape(-1, 10)[::7])
    tv = torch.from_numpy(d["pose"][sp["val"]][:, 3:].reshape(-1, 11, 9)[::7][..., :3])
    with torch.no_grad():
        _, G, s2 = similarity_align(m.chain.kinematics(qv)["p"], tv)
    G, s2 = G.numpy(), float(s2)
    sel = np.linspace(20, len(q_ep) - 20, 6).astype(int)
    lim_cmp = float(np.abs(truth_ep[..., :3] - truth_ep[..., :3].mean(1, keepdims=True)).max()) * 1.15
    fig = plt.figure(figsize=(15, 9.6), dpi=100)
    for i, t in enumerate(sel):
        ax = fig.add_subplot(2, 3, i + 1, projection="3d")
        pe = s2 * (K["p"][t] @ G.T); ae = K["a"][t] @ G.T; oe = display_pivots(pe, s2 * (K["o"][t] @ G.T), ae); Re = np.einsum("ij,kjl->kil", G, K["R"][t])
        draw_model(ax, pe, Re, ae, oe, half, alpha=0.22, lw=0.9, frames=False, axes_len=0.035)
        pt = truth_ep[t][:, :3]
        ax.plot(*pt.T, color="k", lw=1.2, alpha=0.9)
        ax.scatter(*pt.T, color="k", s=14, depthshade=False)
        err = np.linalg.norm(pe - pt, axis=1).mean() * 100
        ax.set_title(f"t = {t / 20:.1f} s | mean module error {err:.1f} cm", fontsize=10)
        style_axes(ax, lim_cmp, 125, centre=pt.mean(0))
    fig.suptitle("Self-learned body model (coloured) vs the true skeleton (black line + dots) on HELD-OUT motion. Model learned with no pose labels; global rotation / mirror / length scale aligned using validation poses.\n"
                 "Coloured boxes = the box with the model's learned inertia (not a learned surface). Pink bars = learned joint axes.", fontsize=10)
    fig.savefig(out / "learned_vs_truth.png", dpi=100)
    plt.close(fig)

    # ---- equivalent box vs truth
    fig, ax = plt.subplots(1, 2, figsize=(10, 4), dpi=100)
    xs = np.arange(3)
    ax[0].bar(xs - 0.18, half * 100, 0.36, label="learned (equivalent box from learned inertia)")
    ax[0].bar(xs + 0.18, np.array(BOX_HALF) * 100, 0.36, label="sim's module box")
    ax[0].set_xticks(xs, ["along chain (x)", "across (y)", "thickness (z)"]); ax[0].set_ylabel("half-extent (cm)"); ax[0].legend(fontsize=8)
    ax[0].set_title("Inertia-implied box vs the sim's box")
    ax[1].axis("off")
    ax[1].text(0, 0.95, "What the model has NOT learned:\n\n- any surface or outline of a module\n- that a module is a triangular prism\n  (a prism and a box can have the same 3 inertias)\n- where the modules touch each other\n  (no contact geometry is in the model)\n\n"
               "What it HAS learned (up to a global rotation,\nmirror image and length scale):\n- where each module's centre of mass is\n- how the modules are oriented\n- where the 10 joint axes are and point\n- a rough mass spread per module", va="top", fontsize=9.5, family="monospace")
    fig.tight_layout()
    fig.savefig(out / "equivalent_box.png", dpi=100)
    print(out)


if __name__ == "__main__":
    main()
