"""協調物資運搬モード: 複数台で物資（青）を後ろから押して、クリックした目的地まで運ぶ.

アルゴリズム (docs/control.md §7):
  1. 物資 → 目的地 の向き u を求め、物資の「後ろ側」に押す位置（スロット）を扇形に並べる
     （スロットは物資と一緒に動き、向きはすべて u）。割り当てはハンガリアン法
  2. 寄せ (approach): 各ロボットが、物資を障害物として太らせた A* 経路でスロットへ回り込む
     （物資の前にいるロボットがまっすぐ向かうと、物資を逆向きに押してしまうため）
  3. 押す (push): 全台がスロットに着いたら、スロットを少し前（物資の中）にずらした参照姿勢を
     Kanayama の軌道追従則で一定速度で追う → 隊形を保ったまま物資を押す
  4. 物資が横に滑ってスロットから大きくずれたら、寄せからやり直す。目的地に着いたら止まってチャイム
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..common.geometry import Pose2D, Vec2, wrap_angle
from ..control.formation import assign_slots
from ..control.path_follow import lookahead_point, pure_pursuit
from ..control.path_planning import plan_path
from ..control.pose_tracking import go_to_pose, kanayama_tracking, saturate
from ..control.safety import avoid_robots
from .base import Mode, RobotCommand, param
from .registry import register_mode

PHASE_APPROACH = "approach"
PHASE_PUSH = "push"
PHASE_DONE = "done"


def pushing_slots(cargo: Vec2, cargo_r: float, goal: Vec2, n: int, body_r: float, standoff: float,
                  spread_deg: float) -> list[Pose2D]:
    """物資の後ろ側に扇形に並べた押す位置. 向きは物資 → 目的地."""
    d = goal - cargo
    u_th = d.angle() if d.norm() > 1e-6 else 0.0
    back = u_th + math.pi
    rad = cargo_r + body_r + standoff
    # 隣のロボットが重ならない角度間隔（弦の長さ ≥ 直径 + 1 cm）
    min_step = 2 * math.asin(min(1.0, (2 * body_r + 0.01) / (2 * rad)))
    step = max(min_step, math.radians(spread_deg) / max(1, n - 1)) if n > 1 else 0.0
    out = []
    for k in range(n):
        a = back + (k - (n - 1) / 2) * step
        out.append(Pose2D(cargo.x + rad * math.cos(a), cargo.y + rad * math.sin(a), u_th))
    return out


@register_mode
class CargoTransportMode(Mode):
    name = "協調物資運搬"
    description = ("物資（青）を複数台で後ろから押して運ぶ。フィールドをクリックすると目的地が移動。"
                   "物資が複数あるときは、ロボット群に一番近いものを運ぶ。")

    @dataclass
    class Params:
        goal_x: float = param(2.5, "目的地 x [m]", min=0.0, max=10.0, step=0.05)
        goal_y: float = param(1.0, "目的地 y [m]", min=0.0, max=10.0, step=0.05)
        pushers: int = param(3, "押す台数（0 で全台）", min=0, max=10, step=1)
        push_speed: float = param(0.08, "押す速さ [m/s]", min=0.02, max=0.2, step=0.01)
        max_speed: float = param(0.20, "寄せの最大速度 [m/s]", min=0.05, max=0.5, step=0.05)
        standoff: float = param(0.03, "寄せ位置の物資からの距離 [m]", min=0.0, max=0.15, step=0.01)
        spread_deg: float = param(70.0, "扇の広がり [deg]", min=0.0, max=150.0, step=5.0)
        goal_tol: float = param(0.08, "到着判定 [m]", min=0.02, max=0.3, step=0.01)
        led_show: bool = param(True, "LED 演出")

    def __init__(self, params=None):
        super().__init__(params)
        self.phase = PHASE_APPROACH
        self.cargo_pos: Vec2 | None = None
        self.assignment: dict[int, int] = {}
        self.team: tuple[int, ...] = ()
        self.paths: dict[int, list[Vec2]] = {}
        self._since_plan = math.inf

    def on_start(self, world) -> None:
        self.phase = PHASE_APPROACH
        self.cargo_pos = None
        self.team = ()
        self.paths.clear()

    def on_field_click(self, x: float, y: float) -> None:
        self.params.goal_x, self.params.goal_y = x, y
        if self.phase == PHASE_DONE:
            self.phase = PHASE_APPROACH

    def _pick_cargo(self, world, robots) -> tuple[Vec2, float] | None:
        if not world.cargo:
            return None
        if self.cargo_pos is not None:      # 前回の物資を追い続ける
            ref = self.cargo_pos
        else:
            ps = [r.pose.pos for r in robots.values()]
            ref = Vec2(sum(q.x for q in ps) / len(ps), sum(q.y for q in ps) / len(ps))
        c = min(world.cargo, key=lambda o: (Vec2(o.x, o.y) - ref).norm())
        return Vec2(c.x, c.y), c.r

    def step(self, world, dt):
        p = self.params
        robots = world.usable_robots()
        if not robots:
            self.status = "制御可能なロボットがいません"
            return {}
        picked = self._pick_cargo(world, robots)
        if picked is None:
            self.status = "物資（青）が見つかりません → 停止"
            return {rid: RobotCommand() for rid in robots}
        cargo, cargo_r = picked
        self.cargo_pos = cargo
        goal = Vec2(p.goal_x, p.goal_y)
        body_r = max(r.params.body_radius for r in robots.values())
        cmds: dict[int, RobotCommand] = {rid: RobotCommand() for rid in robots}   # 押さないロボットは待機
        self.viz.targets.clear()
        self.viz.paths.clear()
        self.viz.points = [(goal.x, goal.y, "目的地")]

        if (goal - cargo).norm() < p.goal_tol:
            if self.phase != PHASE_DONE:
                for c in cmds.values():
                    c.buzzer = "chime"
            self.phase = PHASE_DONE
            self.status = "✓ 物資を目的地に運びました（クリックで次の目的地）"
            return cmds
        if self.phase == PHASE_DONE:
            self.phase = PHASE_APPROACH

        # 押す班を決める（物資に近い順）。班のメンバーが変わったら寄せからやり直す
        n = len(robots) if p.pushers <= 0 else min(p.pushers, len(robots))
        team = tuple(sorted(sorted(robots, key=lambda rid: (robots[rid].pose.pos - cargo).norm())[:n]))
        slots = pushing_slots(cargo, cargo_r, goal, n, body_r, p.standoff, p.spread_deg)
        if team != self.team:
            self.team = team
            self.assignment = assign_slots({i: robots[i].pose.pos for i in team}, slots)
            self.phase = PHASE_APPROACH
            self.paths.clear()

        errs = {}
        for rid in team:
            s = slots[self.assignment[rid]]
            r = robots[rid]
            errs[rid] = (r.pose.distance_to(s), abs(wrap_angle(s.th - r.pose.th)))
            self.viz.targets[rid] = s
        if self.phase == PHASE_APPROACH and all(d < 0.04 and a < math.radians(15) for d, a in errs.values()):
            self.phase = PHASE_PUSH
        elif self.phase == PHASE_PUSH and any(d > 0.10 or a > math.radians(40) for d, a in errs.values()):
            self.phase = PHASE_APPROACH       # 物資が滑ってずれた → 寄せ直し
            self.paths.clear()

        if self.phase == PHASE_PUSH:
            self._push(robots, team, slots, p, cmds)
        else:
            self._approach(world, robots, team, slots, cargo, cargo_r, body_r, p, dt, cmds)
        dist = (goal - cargo).norm()
        label = "押しています" if self.phase == PHASE_PUSH else "押す位置へ移動中"
        self.status = f"{label}: 物資→目的地 {dist:.2f} m, 班 " + ", ".join(f"#{i}" for i in team)
        return cmds

    def _approach(self, world, robots, team, slots, cargo, cargo_r, body_r, p, dt, cmds) -> None:
        self._since_plan += dt
        replan = self._since_plan > 0.5
        if replan:
            self._since_plan = 0.0
        # 物資と、班以外のロボットは障害物。人・障害物も避ける
        obstacles = [(Vec2(o.x, o.y), o.r) for o in world.obstacles + world.persons]
        obstacles += [(Vec2(o.x, o.y), o.r) for o in world.cargo]
        for rid in team:
            r = robots[rid]
            s = slots[self.assignment[rid]]
            pos = r.pose.pos
            v_max = min(p.max_speed, r.params.max_speed)
            if r.pose.distance_to(s) < 0.12:
                v, w, _ = go_to_pose(r.pose, s, min(v_max, 0.1), 2.5)
            else:
                path = self.paths.get(rid)
                if replan or path is None:
                    path = plan_path(world.field_w, world.field_h, pos, s.pos, obstacles, body_r, margin=0.02)
                    if path is None:
                        cmds[rid] = RobotCommand()
                        continue
                    self.paths[rid] = path
                while len(path) > 2 and (path[1] - pos).norm() < 0.1:
                    path.pop(0)
                goal_pt = lookahead_point(path[1:] or path, pos, 0.1) or s.pos
                v, w = pure_pursuit(r.pose, goal_pt, v_max)
                self.viz.paths[f"寄せ#{rid}"] = [(q.x, q.y) for q in [pos, *path[1:]]]
            others = [o.pose.pos for oid, o in robots.items() if oid != rid]
            v, w = avoid_robots(r.pose, v, w, others, r.params.body_radius, influence=0.08)
            cmd = RobotCommand(vx=v, wz=w, us_stop_dist=0.0, us_slow_dist=0.01)
            if p.led_show:
                cmd.led = (0, 120, 255, "blink")
            cmds[rid] = cmd

    def _push(self, robots, team, slots, p, cmds) -> None:
        for rid in team:
            r = robots[rid]
            s = slots[self.assignment[rid]]
            # スロットより少し前（物資にめり込む側）を参照にして、押し付けながら一定速度で進む
            ref = s.compose(Pose2D(0.02, 0.0, 0.0))
            v, w = kanayama_tracking(r.pose, ref, p.push_speed, 0.0)
            v, w = saturate(max(0.0, v), w, min(p.max_speed, r.params.max_speed), 2.0)
            # 物資に接しているので超音波の前方停止は効かせない（後方・人の近くの制限は効く）
            cmd = RobotCommand(vx=v, wz=w, us_stop_dist=0.0, us_slow_dist=0.01)
            if p.led_show:
                cmd.led = (0, 200, 80, "breath")
            cmds[rid] = cmd
