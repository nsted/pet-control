"""Offscreen MP4 rendering for the floating robot, with an optional translucent ghost of the self-model's estimate drawn over the truth."""

from __future__ import annotations

import subprocess
from pathlib import Path

import mujoco
import numpy as np

from petctl.rl.video import burn_caption_wrapped
from petctl.sim.model_builder import BOX_HALF

MEDIA_ROOT = Path("docs/media/self_model")      # git-ignored; layout: <profile>/<run>/<name>.mp4


def rot6d_to_mat(r6: np.ndarray) -> np.ndarray:
    """(n, 6) first-two-columns encoding -> (n, 3, 3) rotation matrices (Gram-Schmidt)."""
    a, b = r6[:, :3], r6[:, 3:6]
    a = a / (np.linalg.norm(a, axis=1, keepdims=True) + 1e-9)
    b = b - (a * b).sum(1, keepdims=True) * a
    b = b / (np.linalg.norm(b, axis=1, keepdims=True) + 1e-9)
    return np.stack([a, b, np.cross(a, b)], axis=2)


def head_world_mats(head_world: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """``head_world`` = (3 position + 4 quaternion) -> (R, p)."""
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, head_world[3:7].astype(float))
    return R.reshape(3, 3), head_world[:3].astype(float)


def err_color(err_m: float, alpha: float = 0.55) -> tuple[float, float, float, float]:
    """Green (< 1 cm) through yellow to red (>= 4 cm)."""
    t = float(np.clip((err_m * 100 - 1.0) / 3.0, 0.0, 1.0))
    return (0.2 + 0.8 * t, 0.9 - 0.6 * t, 0.25, alpha)


def draw_ghost(scene: mujoco.MjvScene, est_pose: np.ndarray, head_world: np.ndarray, true_pose: np.ndarray | None = None, alpha: float = 0.55) -> None:
    """Add the estimated module boxes (head-frame poses mapped through the TRUE head pose) to ``scene``; coloured by error when ``true_pose`` is given."""
    R0, p0 = head_world_mats(head_world)
    Rk = rot6d_to_mat(est_pose[:, 3:9])
    for k in range(len(est_pose)):
        if scene.ngeom >= scene.maxgeom:
            break
        pos = R0 @ est_pose[k, :3] + p0
        mat = (R0 @ Rk[k]).reshape(9)
        rgba = (0.1, 0.8, 0.9, alpha) if true_pose is None else err_color(float(np.linalg.norm(est_pose[k, :3] - true_pose[k, :3])), alpha)
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_BOX, np.array(BOX_HALF) * 1.05, pos, mat, np.array(rgba, np.float32))
        scene.ngeom += 1


class VideoWriter:
    """ffmpeg pipe for RGB frames of a fixed size."""

    def __init__(self, path: Path, size: tuple[int, int], fps: int) -> None:
        """Open ``path`` for writing."""
        path.parent.mkdir(parents=True, exist_ok=True)
        self.size = size
        self.ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}", "-r", str(fps), "-i", "-",
                                    "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", str(path)], stdin=subprocess.PIPE)

    def write(self, frame: np.ndarray) -> None:
        """Append one (H, W, 3) uint8 frame."""
        assert self.ff.stdin is not None
        self.ff.stdin.write(np.ascontiguousarray(frame).tobytes())

    def close(self) -> None:
        """Finish the file."""
        assert self.ff.stdin is not None
        self.ff.stdin.close()
        self.ff.wait()


class SceneRenderer:
    """Renders a ``PetSim`` with a tracking camera; contact points can be shown."""

    def __init__(self, sim, size: tuple[int, int] = (1280, 720), distance: float = 0.7, azimuth: float = 130.0, elevation: float = -30.0, contacts: bool = True) -> None:
        """Create the offscreen renderer."""
        self.sim, self.size = sim, size
        sim.model.vis.global_.offwidth, sim.model.vis.global_.offheight = size
        sim.model.vis.quality.offsamples = 8
        self.rend = mujoco.Renderer(sim.model, height=size[1], width=size[0])
        self.cam = mujoco.MjvCamera()
        self.cam.distance, self.cam.azimuth, self.cam.elevation = distance, azimuth, elevation
        self.opt = mujoco.MjvOption()
        if contacts:
            self.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
            self.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = False

    def frame(self, caption: str, ghost: tuple[np.ndarray, np.ndarray, np.ndarray | None] | None = None, azimuth: float | None = None) -> np.ndarray:
        """One captioned frame; ``ghost`` = (est_pose, head_world, true_pose or None)."""
        if azimuth is not None:
            self.cam.azimuth = azimuth
        self.cam.lookat[:] = self.sim.data.subtree_com[1]
        self.rend.update_scene(self.sim.data, camera=self.cam, scene_option=self.opt)
        if ghost is not None:
            draw_ghost(self.rend.scene, *ghost)
        return burn_caption_wrapped(self.rend.render(), caption)
