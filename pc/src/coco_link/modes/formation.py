"""フォーメーションモード: 指定した隊形にロボットを整列させる（回転させてパフォーマンスも可能）.

アルゴリズム (docs/control.md §3):
  1. 隊形中心姿勢 C(t) と隊形形状からスロット目標姿勢を生成（仮想構造法）
  2. ロボット集合が変わったときだけハンガリアン法でスロットを割り当て直す
  3. 各ロボットは自分のスロットへ極座標フィードバックで向かう。近くのロボットは避ける
  4. 隊形がフィールドからはみ出すときは中心をずらして収める。到着判定にはヒステリシスを持たせる
  5. 隣との間隔が狭いので、超音波・ロボット間回避の効き始めの距離を間隔に合わせて縮める
     （既定の 30 cm のままだと、隣のロボットに反応して密な隊形が完成しない）
"""

from __future__ import annotations

import colorsys
import math
from dataclasses import dataclass

from ..common.geometry import Pose2D, wrap_angle
from ..control.formation import SHAPES, assign_slots, formation_offsets, slot_poses
from ..control.pose_tracking import GoToPoseGains, go_to_pose
from ..control.safety import avoid_robots
from .base import Mode, RobotCommand, param
from .registry import register_mode


@register_mode
class FormationMode(Mode):
    name = "フォーメーション"
    description = "隊形（横一列・縦一列・円・V字・格子・ハート）に整列する。フィールドをクリックすると隊形の中心が移動。"

    @dataclass
    class Params:
        shape: str = param("circle", "隊形", choices=SHAPES)
        spacing: float = param(0.25, "間隔 [m]", min=0.12, max=1.0, step=0.01)
        center_x: float = param(1.5, "中心 x [m]", min=0.0, max=10.0, step=0.05)
        center_y: float = param(1.0, "中心 y [m]", min=0.0, max=10.0, step=0.05)
        heading_deg: float = param(90.0, "向き [deg]", min=-180.0, max=180.0, step=5.0)
        rotate_dps: float = param(0.0, "回転速度 [deg/s]", min=-60.0, max=60.0, step=5.0)
        max_speed: float = param(0.25, "最大速度 [m/s]", min=0.05, max=0.5, step=0.05)
        led_show: bool = param(True, "LED 演出")

    def __init__(self, params=None):
        super().__init__(params)
        self.assignment: dict[int, int] = {}
        self._ids: tuple[int, ...] = ()
        self._heading = 0.0
        self._arrived_all = False
        self._arrived: set[int] = set()     # 到着済み（ヒステリシス付き）

    ARRIVE_TOL = 0.03        # [m] これ以内で到着
    LEAVE_TOL = 0.05         # [m] 到着済みはこれを超えるまで到着のまま（判定・LED のチャタリング防止）

    def on_start(self, world) -> None:
        self._heading = math.radians(self.params.heading_deg)
        self._ids = ()
        self._arrived_all = False

    def update_params(self, params) -> None:
        shape_changed = params.shape != self.params.shape
        if params.heading_deg != self.params.heading_deg:
            self._heading = math.radians(params.heading_deg)
        super().update_params(params)
        if shape_changed:
            self._ids = ()   # 再割り当て

    def on_field_click(self, x: float, y: float) -> None:
        self.params.center_x, self.params.center_y = x, y

    def center(self) -> Pose2D:
        return Pose2D(self.params.center_x, self.params.center_y, self._heading)

    def fitted_center(self, n: int, world_w: float, world_h: float, margin: float) -> tuple[Pose2D, bool]:
        """隊形全体がフィールドに収まるように中心をずらす. 戻り値 (中心, ずらしたか)."""
        p = self.params
        c = self.center()
        offs = formation_offsets(p.shape, n, p.spacing)
        if not offs:
            return c, False
        if p.rotate_dps:        # 回転中はどの向きでも収まるよう外接円で考える
            rad = max(o.norm() for o in offs)
            lo_x = lo_y = rad
            hi_x = hi_y = rad
        else:
            pts = [o.rotated(c.th) for o in offs]
            lo_x, hi_x = -min(q.x for q in pts), max(q.x for q in pts)
            lo_y, hi_y = -min(q.y for q in pts), max(q.y for q in pts)
        x = self._clamp(c.x, lo_x + margin, world_w - hi_x - margin, world_w / 2)
        y = self._clamp(c.y, lo_y + margin, world_h - hi_y - margin, world_h / 2)
        return Pose2D(x, y, c.th), (abs(x - c.x) > 1e-6 or abs(y - c.y) > 1e-6)

    @staticmethod
    def _clamp(v: float, lo: float, hi: float, mid: float) -> float:
        return mid if lo > hi else min(max(v, lo), hi)

    def step(self, world, dt):
        p = self.params
        robots = world.usable_robots()
        if not robots:
            self.status = "制御可能なロボットがいません（接続・ビジョン認識を確認）"
            return {}
        if p.rotate_dps and self._arrived_all:
            self._heading = wrap_angle(self._heading + math.radians(p.rotate_dps) * dt)
        body_r = max(r.params.body_radius for r in robots.values())
        center, shifted = self.fitted_center(len(robots), world.field_w, world.field_h, body_r + 0.02)
        slots = slot_poses(p.shape, len(robots), p.spacing, center)
        ids = tuple(sorted(robots))
        if ids != self._ids:
            self.assignment = assign_slots({i: r.pose.pos for i, r in robots.items()}, slots)
            self._ids = ids
            self._arrived.clear()
        # 隣との隙間に合わせて、超音波とロボット間回避の効き始めを縮める (PROJECT_REVIEW B10)
        gap = p.spacing - 2 * body_r
        us_slow = min(0.30, max(0.06, gap))
        us_stop = min(0.08, 0.5 * us_slow)
        influence = min(0.25, max(0.05, gap))
        rotating = bool(p.rotate_dps) and self._arrived_all

        gains = GoToPoseGains(pos_tol=self.ARRIVE_TOL)
        cmds: dict[int, RobotCommand] = {}
        arrived = 0
        self.viz.targets.clear()
        for rid, r in robots.items():
            target = slots[self.assignment[rid]]
            self.viz.targets[rid] = target
            v_max = min(p.max_speed, r.params.max_speed)
            dist = r.pose.distance_to(target)
            th_err = abs(wrap_angle(target.th - r.pose.th))
            held = (rid in self._arrived and not rotating and dist < self.LEAVE_TOL
                    and th_err < gains.th_tol * 1.5)
            if held:
                v, w, ok = 0.0, 0.0, True
            else:
                v, w, ok = go_to_pose(r.pose, target, v_max, 3.0, gains)
                if rotating:
                    ok = dist < self.LEAVE_TOL     # 回転中は位置だけで判定
                elif rid in self._arrived and dist < self.LEAVE_TOL:
                    ok = True
            if ok:
                self._arrived.add(rid)
            else:
                self._arrived.discard(rid)
            others = [o.pose.pos for oid, o in robots.items() if oid != rid]
            v, w = avoid_robots(r.pose, v, w, others, r.params.body_radius, influence=influence)
            arrived += ok
            cmd = RobotCommand(vx=v, wz=w, us_stop_dist=us_stop, us_slow_dist=us_slow)
            if p.led_show:
                hue = self.assignment[rid] / max(1, len(robots))
                rgb = tuple(int(c * 255) for c in colorsys.hsv_to_rgb(hue, 1.0, 1.0))
                cmd.led = (*rgb, "solid") if ok else (255, 255, 255, "blink")
            cmds[rid] = cmd
        if arrived == len(robots) and not self._arrived_all:
            self._arrived_all = True
            for c in cmds.values():
                c.buzzer = "chime"
        elif arrived < len(robots) * 0.5 and not p.rotate_dps:
            self._arrived_all = False
        self.status = (f"{p.shape}: {arrived}/{len(robots)} 台到着" + (" ✓ 完成" if self._arrived_all else "")
                       + ("（フィールドに収まるよう中心をずらしました）" if shifted else ""))
        return cmds
