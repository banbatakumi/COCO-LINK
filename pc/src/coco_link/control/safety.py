"""安全機能: 超音波による速度制限と、ロボット間の衝突回避. docs/control.md §5."""

from __future__ import annotations

import math
from collections.abc import Iterable

from ..common.geometry import Pose2D, Vec2, wrap_angle

US_STOP_DIST = 0.08
US_SLOW_DIST = 0.30


def ultrasonic_speed_limit(v: float, us_front: float | None, us_rear: float | None,
                           stop_dist: float = US_STOP_DIST, slow_dist: float = US_SLOW_DIST) -> float:
    """進行方向の超音波距離に応じて速度を線形に絞る. stop_dist 以下で 0."""
    d = us_front if v > 0 else us_rear
    if d is None:
        return v
    k = (d - stop_dist) / max(slow_dist - stop_dist, 1e-6)
    return v * max(0.0, min(1.0, k))


def limited_speed(vx: float, us_front: float | None, us_rear: float | None,
                  stop_dist: float | None = None, slow_dist: float | None = None) -> float:
    """RobotCommand の上書き値（None なら既定値）で超音波の速度制限をかける."""
    return ultrasonic_speed_limit(vx, us_front, us_rear,
                                  US_STOP_DIST if stop_dist is None else stop_dist,
                                  US_SLOW_DIST if slow_dist is None else slow_dist)


def avoid_robots(pose: Pose2D, v: float, w: float, others: Iterable[Vec2], radius: float,
                 influence: float = 0.25, k_turn: float = 2.0) -> tuple[float, float]:
    """前方 ±60° にいる他ロボットとの距離に応じて減速し、相手と反対側へ曲がる（簡易ポテンシャル法）."""
    if v == 0.0:
        return v, w
    heading = pose.th if v > 0 else wrap_angle(pose.th + math.pi)
    scale = 1.0
    dw = 0.0
    for o in others:
        d = o - pose.pos
        dist = d.norm() - 2 * radius
        if dist > influence:
            continue
        bearing = wrap_angle(d.angle() - heading)
        if abs(bearing) > math.radians(60):
            continue
        k = max(0.0, dist) / influence
        scale = min(scale, k)
        dw += -math.copysign(k_turn * (1 - k), bearing) * (1 if v > 0 else -1)
    return v * scale, w + dw


PERSON_ZONE_M = 0.30        # 人の外周からこの距離以内では
PERSON_ZONE_V = 0.15        # 並進速度をこれ以下に制限 [m/s]


def person_speed_limit(pose: Pose2D, v: float, persons: Iterable[tuple[Vec2, float]],
                       zone: float = PERSON_ZONE_M, v_limit: float = PERSON_ZONE_V) -> float:
    """人（緑）の近くでは、どのモードでも速度を抑える (PROJECT_REVIEW F9).

    persons は (中心, 半径) の列。ロボット中心から人の外周までが zone 以内なら |v| ≤ v_limit。
    高齢者・子どもの近くでぶつかっても危なくない速さにする、という説明しやすい単純な規則。
    """
    for c, r in persons:
        if (c - pose.pos).norm() - r < zone:
            return max(-v_limit, min(v_limit, v))
    return v
