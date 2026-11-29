"""目的地へ移動（経路計画）モード: クリックした場所へ、障害物・人・物資を避けて全台で移動する.

アルゴリズム (docs/control.md §6):
  1. 目的地のまわりに格子状の到着位置（スロット）を作り、ハンガリアン法で割り当てる
  2. 各ロボットが、障害物（赤）・物資（青）・人（緑）を太らせた占有格子で A* により経路を計画する
     （目的地が変わったとき・一定周期ごと・経路から外れたときに計画し直す）
  3. 経路を Pure Pursuit でたどり、最後は極座標フィードバックでスロットに止まる
  4. ほかのロボットとは既存の回避（avoid_robots）で譲り合う
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..common.geometry import Pose2D, Vec2
from ..control.formation import assign_slots, slot_poses
from ..control.path_follow import lookahead_point, pure_pursuit
from ..control.path_planning import plan_path
from ..control.pose_tracking import go_to_pose
from ..control.safety import avoid_robots
from .base import Mode, RobotCommand, param
from .registry import register_mode

REPLAN_S = 1.0            # 定期的に計画し直す周期 [s]（人や障害物が動くため）
OFF_PATH_M = 0.15         # 経路からこれ以上離れたら計画し直す


def obstacle_circles(world, include_persons: bool = True) -> list[tuple[Vec2, float]]:
    obs = [(Vec2(o.x, o.y), o.r) for o in world.obstacles + world.cargo]
    if include_persons:
        obs += [(Vec2(o.x, o.y), o.r) for o in world.persons]
    return obs


def _dist_to_polyline(p: Vec2, pts: list[Vec2]) -> float:
    best = math.inf
    for a, b in zip(pts, pts[1:], strict=False):
        ab = b - a
        L2 = ab.x * ab.x + ab.y * ab.y
        k = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / L2))
        best = min(best, (p - (a + ab * k)).norm())
    return best


@register_mode
class GotoMode(Mode):
    name = "目的地へ移動（経路計画）"
    description = "フィールドをクリックした場所へ、障害物・人・物資を避けて全台が移動する（A* 経路計画）。"

    @dataclass
    class Params:
        goal_x: float = param(2.4, "目的地 x [m]", min=0.0, max=10.0, step=0.05)
        goal_y: float = param(1.0, "目的地 y [m]", min=0.0, max=10.0, step=0.05)
        spacing: float = param(0.25, "到着時の間隔 [m]", min=0.15, max=0.6, step=0.05)
        max_speed: float = param(0.20, "最大速度 [m/s]", min=0.05, max=0.5, step=0.05)
        margin: float = param(0.05, "障害物との余裕 [m]", min=0.0, max=0.3, step=0.01)
        lookahead: float = param(0.12, "注視距離 [m]", min=0.05, max=0.5, step=0.01)
        avoid_persons: bool = param(True, "人も避ける")

    def __init__(self, params=None):
        super().__init__(params)
        self.paths: dict[int, list[Vec2]] = {}
        self.assignment: dict[int, int] = {}
        self._key: tuple = ()
        self._since_plan = math.inf

    def on_start(self, world) -> None:
        self.paths.clear()
        self._key = ()
        self._since_plan = math.inf

    def on_field_click(self, x: float, y: float) -> None:
        self.params.goal_x, self.params.goal_y = x, y

    def step(self, world, dt):
        p = self.params
        robots = world.usable_robots()
        if not robots:
            self.status = "制御可能なロボットがいません"
            return {}
        goal = Pose2D(p.goal_x, p.goal_y, 0.0)
        slots = slot_poses("grid", len(robots), p.spacing, goal)
        key = (tuple(sorted(robots)), round(p.goal_x, 3), round(p.goal_y, 3), p.spacing)
        if key != self._key:
            self.assignment = assign_slots({i: r.pose.pos for i, r in robots.items()}, slots)
            self._key = key
            self._since_plan = math.inf
        self._since_plan += dt
        obstacles = obstacle_circles(world, p.avoid_persons)
        body_r = max(r.params.body_radius for r in robots.values())
        replan_all = self._since_plan >= REPLAN_S
        if replan_all:
            self._since_plan = 0.0

        cmds: dict[int, RobotCommand] = {}
        self.viz.paths.clear()
        self.viz.targets.clear()
        arrived = 0
        failed = []
        for rid, r in robots.items():
            target = slots[self.assignment[rid]]
            self.viz.targets[rid] = target
            pos = r.pose.pos
            path = self.paths.get(rid)
            if replan_all or path is None or _dist_to_polyline(pos, path) > OFF_PATH_M:
                path = plan_path(world.field_w, world.field_h, pos, target.pos, obstacles, body_r, p.margin)
                if path is None:
                    failed.append(rid)
                    self.paths.pop(rid, None)
                    cmds[rid] = RobotCommand()
                    continue
                self.paths[rid] = path
            v_max = min(p.max_speed, r.params.max_speed)
            # 通過済みの折れ点を捨てる（後ろの点を目指して引き返さないように）
            while len(path) > 2 and (path[1] - pos).norm() < p.lookahead:
                path.pop(0)
            remaining = path[1:] if len(path) > 1 else path
            if r.pose.distance_to(target) < 0.15:
                v, w, ok = go_to_pose(r.pose, target, v_max, 3.0)
            else:
                goal_pt = lookahead_point(remaining, pos, p.lookahead) or target.pos
                v, w = pure_pursuit(r.pose, goal_pt, v_max)
                ok = False
            others = [o.pose.pos for oid, o in robots.items() if oid != rid]
            v, w = avoid_robots(r.pose, v, w, others, r.params.body_radius)
            arrived += ok
            cmds[rid] = RobotCommand(vx=v, wz=w)
            self.viz.paths[f"plan#{rid}"] = [(q.x, q.y) for q in [pos, *remaining]]
        self.status = f"目的地 ({p.goal_x:.2f}, {p.goal_y:.2f}): {arrived}/{len(robots)} 台到着"
        if failed:
            self.status += f"  ⚠ 経路が見つからない: {', '.join(f'#{i}' for i in failed)}"
        return cmds
