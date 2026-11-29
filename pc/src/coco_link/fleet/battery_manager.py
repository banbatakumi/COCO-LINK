"""バッテリー管理: 電池が減ったロボットを隊形から外し、待機場所（ドック）へ退避させる (PROJECT_REVIEW F8).

ControlCore の supervisor として、モードより先に毎周期呼ばれる:
  1. 電圧 batt_v が retire_v を hold_s 続けて下回ったロボットを「退避中」にする（RobotState.retiring = True）
     → World.usable_robots() から外れるので、モードは残りの台数で隊形を組み直す（割り当ては自動で再計算）
  2. 退避中のロボットは空いているドックへ向かい、着いたら止まる（LED 橙）
  3. 電池交換・充電で resume_v を上回ったら退避を解除し、モードに戻す
ファームの LOW_BATT（4.2 V で停止）より手前で退避させるので、フィールドの真ん中で止まって邪魔にならない。
"""

from __future__ import annotations

from dataclasses import dataclass, field

from ..common.geometry import Pose2D, Vec2
from ..control.pose_tracking import go_to_point
from ..modes.base import RobotCommand
from .world_model import World


@dataclass
class BatteryPolicy:
    retire_v: float = 4.4        # これを下回ったら退避（ファームの batt_low_v 4.2 V より手前）
    resume_v: float = 4.7        # これを上回ったら復帰（電池交換・充電の後）
    hold_s: float = 5.0          # 一瞬の電圧降下（加速時）で退避しないよう、続いた時間で判定
    speed: float = 0.15


@dataclass
class BatteryManager:
    docks: list[Vec2] = field(default_factory=list)
    policy: BatteryPolicy = field(default_factory=BatteryPolicy)
    active: bool = True
    retiring: dict[int, int] = field(default_factory=dict)    # rid -> ドック番号
    _low_since: dict[int, float] = field(default_factory=dict)

    @staticmethod
    def default_docks(field_w: float, field_h: float, n: int = 8) -> list[Vec2]:
        """フィールド下端に並べた待機場所."""
        return [Vec2(0.2 + 0.25 * i, 0.15) for i in range(n) if 0.2 + 0.25 * i < field_w - 0.1]

    def step(self, world: World, dt: float) -> dict[int, RobotCommand]:
        if not self.active:
            self.retiring.clear()
            self._low_since.clear()
            return {}
        pol = self.policy
        docks = self.docks or self.default_docks(world.field_w, world.field_h)
        for rid, r in world.robots.items():
            v = r.telemetry.batt_v if r.telemetry else None
            if v is None or v <= 0:
                continue
            if rid in self.retiring:
                if v > pol.resume_v:
                    del self.retiring[rid]
                    self._low_since.pop(rid, None)
                continue
            if v < pol.retire_v:
                self._low_since[rid] = self._low_since.get(rid, world.t)
                if world.t - self._low_since[rid] >= pol.hold_s:
                    used = set(self.retiring.values())
                    free = [i for i in range(len(docks)) if i not in used]
                    if free and r.pose is not None:
                        self.retiring[rid] = min(free, key=lambda i: (docks[i] - r.pose.pos).norm())
                    elif free:
                        self.retiring[rid] = free[0]
            else:
                self._low_since.pop(rid, None)

        cmds: dict[int, RobotCommand] = {}
        for rid, dock in list(self.retiring.items()):
            r = world.robots.get(rid)
            if r is None:
                continue
            r.retiring = True
            if r.pose is None or not r.connected:
                cmds[rid] = RobotCommand()
                continue
            target = docks[dock]
            v, w, _ = go_to_point(r.pose, target.x, target.y, min(self.policy.speed, r.params.max_speed), 3.0,
                                  tol=0.04)
            cmds[rid] = RobotCommand(vx=v, wz=w, led=(255, 120, 0, "breath"))
        return cmds

    def dock_poses(self) -> list[Pose2D]:
        return [Pose2D(d.x, d.y, 0.0) for d in self.docks]
