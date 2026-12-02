"""マーカー取り付け位置（回転中心からのずれ）の推定.

その場旋回 (vx ≈ 0, |wz| > 0) の間、回転中心 c は止まっていて、ビジョンが測るマーカー中心 p は
    p = c + R(θ) d        (d: ロボット座標系でのマーカー位置)
の円を描く。旋回区間ごとに c と d を線形最小二乗で求め、d の中央値を推定値とする。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class SpinFit:
    t0: float
    t1: float
    rotation: float          # 区間内の回転角 [rad]
    offset_x: float          # d (x前) [m]
    offset_y: float          # d (y左) [m]
    center_x: float
    center_y: float
    rms: float               # 当てはめ残差 [m]


def fit_spin(poses: np.ndarray) -> tuple[float, float, float, float, float]:
    """poses: (N, 3) の [x, y, θ]. 戻り値 (dx, dy, cx, cy, rms)."""
    th = poses[:, 2]
    c, s = np.cos(th), np.sin(th)
    one, zero = np.ones_like(th), np.zeros_like(th)
    a = np.vstack([np.column_stack([one, zero, c, -s]), np.column_stack([zero, one, s, c])])
    b = np.concatenate([poses[:, 0], poses[:, 1]])
    sol, *_ = np.linalg.lstsq(a, b, rcond=None)
    rms = float(np.sqrt(np.mean((a @ sol - b) ** 2)))
    return float(sol[2]), float(sol[3]), float(sol[0]), float(sol[1]), rms


def spin_windows(cmd_t: np.ndarray, cmd_vx: np.ndarray, cmd_wz: np.ndarray, delay: float = 0.4,
                 min_duration: float = 0.6, vx_tol: float = 0.02, wz_min: float = 0.5) -> list[tuple[float, float]]:
    """cmd_vel がその場旋回（同じ向き）だった区間を、応答遅れ delay だけずらして返す."""
    ok = (np.abs(cmd_vx) < vx_tol) & (np.abs(cmd_wz) > wz_min)
    out: list[tuple[float, float]] = []
    start = None
    for i in range(len(cmd_t)):
        same_dir = start is not None and np.sign(cmd_wz[i]) == np.sign(cmd_wz[start])
        if ok[i] and (start is None or same_dir):
            if start is None:
                start = i
            continue
        if start is not None and cmd_t[i - 1] - cmd_t[start] >= min_duration:
            out.append((cmd_t[start] + delay, cmd_t[i - 1] + delay))
        start = i if ok[i] else None
    if start is not None and cmd_t[-1] - cmd_t[start] >= min_duration:
        out.append((cmd_t[start] + delay, cmd_t[-1] + delay))
    return out


def estimate_marker_offset(vis_t: np.ndarray, vis_pose: np.ndarray, windows: list[tuple[float, float]],
                           min_rotation: float = 0.5) -> list[SpinFit]:
    """各旋回区間で当てはめる. 回転が min_rotation [rad] 未満の区間は精度が出ないので除く."""
    fits = []
    for t0, t1 in windows:
        m = (vis_t >= t0) & (vis_t <= t1)
        if m.sum() < 5:
            continue
        p = vis_pose[m].copy()
        p[:, 2] = np.unwrap(p[:, 2])
        rot = float(p[-1, 2] - p[0, 2])
        if abs(rot) < min_rotation:
            continue
        dx, dy, cx, cy, rms = fit_spin(p)
        fits.append(SpinFit(t0, t1, rot, dx, dy, cx, cy, rms))
    return fits
