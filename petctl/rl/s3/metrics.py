"""S3 command-tracking metric, rev. 1 (STAGE_3_GATES_PROPOSAL "Rev. 1"; reviewer findings 2, 4, 5, 7). Pure functions shared by the training reward, the evaluator and the tests.

One normalised error for every family: e = sqrt((|v - v_cmd| / s_v)^2 + ((w - w_cmd) / s_w)^2) with s_v = max(|v_cmd|, 0.05 m/s), s_w = max(|w_cmd|, 0.5 rad/s) (stop: 0.03 m/s, 0.3 rad/s), so a zero component
is scored against 0 (spinning on a translate command or drifting on a turn costs) and a turn on a combined command scores 0 on the translation part. T = min(1 - e, 1), floored at -3. Yaw comes from the horizontal
chords (i, i + 5) that are at least 8 cm long, counted only when >= 3 of them agree within 0.3 rad/s of their median.
"""

from __future__ import annotations

import math

import numpy as np

STOP_V_SCALE, STOP_W_SCALE = 0.03, 0.3
V_SCALE_MIN, W_SCALE_MIN = 0.05, 0.5
T_FLOOR = -3.0
CHORD_SPAN = 5
CHORD_MIN_LEN_M = 0.08
AGREE_RAD_S = 0.3
MIN_AGREE = 3
FRAME_MIN_LEN_M = 0.08
MIN_CMD = 1e-6
STOP_SPEED_M_S = STOP_V_SCALE   # kept for the old name


def chords(n_modules: int) -> list[tuple[int, int]]:
    """Chords (i, i + 5) between module centres (module 0 is the head)."""
    return [(i, i + CHORD_SPAN) for i in range(n_modules - CHORD_SPAN)]


def chord_state(pos: np.ndarray, ch: list[tuple[int, int]]) -> tuple[np.ndarray, np.ndarray]:
    """(planar angle, planar length) of each chord from module positions ``pos`` (n, 3)."""
    d = np.array([[pos[a, 0] - pos[b, 0], pos[a, 1] - pos[b, 1]] for a, b in ch])
    return np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1])


def frame_heading(pos: np.ndarray, prev: float | None = None) -> float:
    """Segment-frame heading: the horizontal tail-to-head chord (module 0 minus module n - 1); the previous heading is kept when the chord is shorter than 8 cm (curled body)."""
    d = pos[0, :2] - pos[-1, :2]
    if float(np.hypot(*d)) < FRAME_MIN_LEN_M and prev is not None:
        return prev
    return math.atan2(float(d[1]), float(d[0]))


def window_velocity(com: np.ndarray, ang: np.ndarray, length: np.ndarray, t_s: float, h0: float) -> tuple[np.ndarray, float, bool]:
    """(v in the segment frame [vx, vy] m/s, yaw rate rad/s, yaw countable) over a window.

    ``com`` (k, 3) module-mean positions at the window ticks, ``ang`` / ``length`` (k, n_chords) chord angles and lengths at the same ticks. Yaw = the median unwrapped chord rate over the chords that are >= 8 cm at both ends,
    countable only when >= 3 of them lie within 0.3 rad/s of that median.
    """
    d = (com[-1] - com[0])[:2] / t_s
    c, s = math.cos(-h0), math.sin(-h0)
    v = np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])
    a = np.unwrap(ang, axis=0)
    rate = (a[-1] - a[0]) / t_s
    ok = (length[0] >= CHORD_MIN_LEN_M) & (length[-1] >= CHORD_MIN_LEN_M)
    if int(ok.sum()) < MIN_AGREE:
        return v, 0.0, False
    med = float(np.median(rate[ok]))
    if int((np.abs(rate[ok] - med) <= AGREE_RAD_S).sum()) < MIN_AGREE:
        return v, 0.0, False
    return v, med, True


def window_error(v: np.ndarray, yaw: float, countable: bool, cmd: np.ndarray) -> float:
    """e of one window for the command ``cmd`` = (vx, vy, wz); an uncountable yaw counts as error 1 when a turn is commanded and as 0 yaw otherwise."""
    vt, wt = float(np.hypot(cmd[0], cmd[1])), abs(float(cmd[2]))
    stop = vt < MIN_CMD and wt < MIN_CMD
    sv = STOP_V_SCALE if stop else max(vt, V_SCALE_MIN)
    sw = STOP_W_SCALE if stop else max(wt, W_SCALE_MIN)
    ev = float(np.hypot(v[0] - cmd[0], v[1] - cmd[1])) / sv
    if countable:
        ew = (yaw - float(cmd[2])) / sw
    else:
        ew = 1.0 if wt > MIN_CMD else 0.0
    return float(math.hypot(ev, ew))


def t_from_error(e: float) -> float:
    """T = min(1 - e, 1) floored at -3."""
    return float(max(min(1.0 - e, 1.0), T_FLOOR))


def t_score(v: np.ndarray, yaw: float, cmd: np.ndarray, countable: bool = True) -> float | None:
    """T of one window; None for a stop command (stop is scored apart, cost only)."""
    if float(np.hypot(cmd[0], cmd[1])) < MIN_CMD and abs(float(cmd[2])) < MIN_CMD:
        return None
    return t_from_error(window_error(v, yaw, countable, cmd))


def stop_score(v: np.ndarray, yaw: float = 0.0, countable: bool = True) -> float:
    """S_stop of one window = -e with the stop scales (0 when perfectly still; reported, and used only as a cost)."""
    return -window_error(v, yaw, countable, np.zeros(3))
