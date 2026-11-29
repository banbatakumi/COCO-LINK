"""差動2輪ロボットの運動学.

  vx = r (ω_R + ω_L) / 2          ω_L = (vx - wz b/2) / r
  wz = r (ω_R - ω_L) / b          ω_R = (vx + wz b/2) / r
"""

from __future__ import annotations

import math

from ..common.geometry import Pose2D, wrap_angle


def body_to_wheel(vx: float, wz: float, r: float, b: float) -> tuple[float, float]:
    """機体速度 → 車輪角速度 (ω_L, ω_R) [rad/s]."""
    return (vx - wz * b / 2.0) / r, (vx + wz * b / 2.0) / r


def wheel_to_body(wl: float, wr: float, r: float, b: float) -> tuple[float, float]:
    """車輪角速度 → 機体速度 (vx, wz)."""
    return r * (wr + wl) / 2.0, r * (wr - wl) / b


def limit_wheel_speeds(wl: float, wr: float, w_max: float) -> tuple[float, float]:
    """どちらかが w_max を超えたら両輪を同じ比率で縮小する（旋回半径を保つ）."""
    m = max(abs(wl), abs(wr))
    if m > w_max > 0:
        k = w_max / m
        return wl * k, wr * k
    return wl, wr


def integrate_unicycle(pose: Pose2D, vx: float, wz: float, dt: float) -> Pose2D:
    """一定の (vx, wz) で dt 秒進んだ姿勢（円弧で厳密積分）."""
    th = pose.th
    if abs(wz) < 1e-9:
        return Pose2D(pose.x + vx * dt * math.cos(th), pose.y + vx * dt * math.sin(th), th)
    th2 = th + wz * dt
    rad = vx / wz
    return Pose2D(pose.x + rad * (math.sin(th2) - math.sin(th)),
                  pose.y - rad * (math.cos(th2) - math.cos(th)),
                  wrap_angle(th2))


def _advance(pose: Pose2D, dl: float, dr: float, b: float) -> Pose2D:
    """左右の車輪が道のり dl, dr 進んだときの姿勢（その間は円弧とみなす）."""
    return integrate_unicycle(pose, (dl + dr) / 2.0, (dr - dl) / b, 1.0)


def _angles_at(samples, t: float) -> tuple[float, float]:
    """時刻 t の車輪累積角を、前後のサンプルの線形補間（範囲外は端の角速度で外挿）で求める."""
    first, last = samples[0], samples[-1]
    if t <= first.t:
        return first.left_rad - first.wl * (first.t - t), first.right_rad - first.wr * (first.t - t)
    if t >= last.t:
        return last.left_rad + last.wl * (t - last.t), last.right_rad + last.wr * (t - last.t)
    for a, c in zip(samples, samples[1:], strict=False):
        if a.t <= t <= c.t:
            k = (t - a.t) / (c.t - a.t) if c.t > a.t else 0.0
            return a.left_rad + k * (c.left_rad - a.left_rad), a.right_rad + k * (c.right_rad - a.right_rad)
    return last.left_rad, last.right_rad   # pragma: no cover（到達しない）


def integrate_wheel_odometry(pose: Pose2D, t0: float, t1: float, samples, r: float, b: float) -> Pose2D:
    """時刻 t0 の姿勢 pose から t1 まで、車輪の累積回転角の差分で推測航法する.

    samples は時刻順の (t, left_rad, right_rad, wl, wr) を持つ列（fleet.robot_proxy.OdomSample）。
    「最新の速度が一定」と仮定して外挿するより、加減速・旋回の変化を正しく反映できる (PROJECT_REVIEW O5)。
    最後のサンプルより先（t1 > 最終サンプル）は最終サンプルの角速度で外挿する。
    """
    samples = list(samples)
    if not samples or t1 <= t0:
        return pose
    prev_l, prev_r = _angles_at(samples, t0)
    for s in samples:
        if t0 < s.t < t1:
            pose = _advance(pose, (s.left_rad - prev_l) * r, (s.right_rad - prev_r) * r, b)
            prev_l, prev_r = s.left_rad, s.right_rad
    end_l, end_r = _angles_at(samples, t1)
    return _advance(pose, (end_l - prev_l) * r, (end_r - prev_r) * r, b)
