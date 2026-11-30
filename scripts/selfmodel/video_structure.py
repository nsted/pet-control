"""Video: structure discovery. For active vs random experiment choice, shows per round the best candidate's gyro error and which joint it believes sits at each chain position.

    python scripts/selfmodel/video_structure.py <active_run> <random_run> [--tag text]
"""

from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from petctl.selfmodel.render import MEDIA_ROOT  # noqa: E402


def grid(ax, perm, title):
    ax.clear()
    ax.set_xlim(-0.5, 9.5); ax.set_ylim(-0.5, 9.5); ax.set_aspect("equal")
    ax.set_xticks(range(10)); ax.set_yticks(range(10)); ax.grid(True, alpha=0.3)
    ax.set_xlabel("joint index the model believes sits at this chain position", fontsize=8)
    ax.set_ylabel("chain position (0 = next to the head)", fontsize=8)
    ax.plot([-0.5, 9.5], [-0.5, 9.5], color="#2a2", lw=3, alpha=0.25)
    for pos, j in enumerate(perm):
        ax.scatter(j, pos, s=170, color="#2a2" if j == pos else "#d33", zorder=3)
    ax.set_title(title, fontsize=10)


def main() -> None:
    """Render."""
    ap = argparse.ArgumentParser()
    ap.add_argument("active"); ap.add_argument("random"); ap.add_argument("--tag", default="")
    a = ap.parse_args()
    A = json.loads((Path(a.active) / "results.json").read_text())["log"]
    R = json.loads((Path(a.random) / "results.json").read_text())["log"]
    n = min(len(A), len(R))
    out = MEDIA_ROOT / "float_v2" / Path(a.active).name
    out.mkdir(parents=True, exist_ok=True)
    W, H = 1280, 720
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax0, ax1, ax2 = fig.add_axes([0.07, 0.17, 0.4, 0.71]), fig.add_axes([0.52, 0.5, 0.2, 0.38]), fig.add_axes([0.77, 0.5, 0.2, 0.38])
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{W}x{H}", "-r", "10", "-i", "-", "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                           str(out / f"structure_search{('_' + a.tag) if a.tag else ''}.mp4")], stdin=subprocess.PIPE)
    for r in range(n):
        ax0.clear()
        ax0.semilogy([x["ticks"] for x in A[:r + 1]], [x["best_nmse"] for x in A[:r + 1]], "-o", color="#1f77b4", label="active: pick the movement the candidates disagree on most")
        ax0.semilogy([x["ticks"] for x in R[:r + 1]], [x["best_nmse"] for x in R[:r + 1]], "-o", color="#ff7f0e", label="random movement")
        ax0.axhline(0.0012, color="#2a2", ls="--", lw=1); ax0.text(A[0]["ticks"], 0.0014, "correct order fit (0.12%)", color="#2a2", fontsize=8)
        ax0.set_xlim(A[0]["ticks"] * 0.9, max(A[-1]["ticks"], R[-1]["ticks"]) * 1.05); ax0.set_ylim(5e-4, 1.2)
        ax0.set_xlabel("ticks of experience so far (20 ticks = 1 s)"); ax0.set_ylabel("best candidate's tail-gyro error (fraction of signal)")
        ax0.legend(fontsize=8, loc="lower left"); ax0.grid(True, alpha=0.3)
        grid(ax1, A[r]["best_perm"], f"ACTIVE: {A[r]['positions_correct']}/10 positions right")
        grid(ax2, R[r]["best_perm"], f"RANDOM: {R[r]['positions_correct']}/10 positions right")
        fig.suptitle(f"Discovering which joint sits where in the chain (joint order NOT given) | round {r} | {a.tag}", fontsize=11, weight="bold", y=0.97)
        fig.text(0.02, 0.012, "Green dot on the diagonal = correct. Each candidate body predicts the tail gyro from joint angles/rates under zero angular momentum; truth is used only to colour the dots.\n"
                 "Still assumed: single-axis hinge joints, one serial chain, the IMU on the tail.", fontsize=8)
        fig.canvas.draw()
        fr = np.asarray(fig.canvas.buffer_rgba()).tobytes()
        for _ in range(15):
            ff.stdin.write(fr)
    for _ in range(20):
        ff.stdin.write(fr)
    ff.stdin.close(); ff.wait()
    print(out)


if __name__ == "__main__":
    main()
