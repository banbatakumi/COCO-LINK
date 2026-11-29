"""MCAP ログの再生: 記録したビジョンとテレメトリを ControlCore に流し、モードをオフラインで再実行する (PROJECT_REVIEW F6).

実機で起きた不具合（「この場面でロボットが変な方向に曲がった」など）を、PC 上で何度でも再現してデバッグするための道具。
  - /vision/world_state → WorldModel.inject（記録時刻で）
  - /robot/<id>/<type>（ロボット → operator）→ FleetManager に受信したものとして渡す
  - 時計は記録時刻。制御周期ごとに ControlCore.tick() を呼び、モードが出した指令を集める
ロボットへの送信は 127.0.0.1 の discard ポートに向くので、実機には何も届かない。

    from coco_link.datalog.replay import replay
    result = replay("logs/coco_xxx.mcap", mode="フォーメーション")
"""

from __future__ import annotations

import re
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..common.config import NetworkConfig
from ..protocol import Envelope
from ..protocol import messages as m
from ..protocol.codec import _from_jsonable
from .mcap_logger import read_mcap

ROBOT_TOPIC = re.compile(r"^/robot/(\d+)/([a-z_]+)$")    # cmd/ は除く（operator が送った側）
DISCARD_ADDR = ("127.0.0.1", 9)


@dataclass
class ReplayResult:
    ticks: int = 0
    duration_s: float = 0.0
    commands: list[tuple[float, dict[int, tuple[float, float]]]] = field(default_factory=list)  # (時刻, {id: (vx, wz)})
    recorded: list[tuple[float, int, float, float]] = field(default_factory=list)   # 記録されていた cmd_vel
    statuses: list[tuple[float, str]] = field(default_factory=list)

    def summary(self) -> str:
        ids = sorted({rid for _, c in self.commands for rid in c})
        return (f"{self.duration_s:.1f} s を {self.ticks} 周期で再生。ロボット {ids}、"
                f"記録時の cmd_vel {len(self.recorded)} 件")


def _message_from_log(mtype: str, data: dict[str, Any]) -> m.Message | None:
    cls = m.MESSAGE_TYPES.get(mtype)
    if cls is None:
        return None
    body = {k: v for k, v in data.items() if k != "robot_t_ms"}
    return _from_jsonable(cls, body)


def replay(path: str | Path, mode: str | None = None, params: Any = None, control_hz: float = 20.0,
           on_tick: Callable | None = None) -> ReplayResult:
    """ログを再生してモードを実行する. mode=None なら記録された入力を流すだけ（WorldModel の確認用）."""
    from ..fleet.control_core import ControlCore

    msgs = sorted(read_mcap(path), key=lambda x: x[1])
    res = ReplayResult()
    if not msgs:
        return res
    clock = [msgs[0][1]]
    net = NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0,
                        control_hz=control_hz, sync_to_vision=False)
    core = ControlCore(net, clock=lambda: clock[0])
    core.start(thread=False)
    seqs: dict[int, int] = {}
    try:
        if mode is not None:
            core.start_mode(mode, params)
        period = 1.0 / control_hz
        next_tick = msgs[0][1] + period
        for topic, t, data in msgs:
            while t >= next_tick:
                clock[0] = next_tick
                snap = core.tick()
                res.ticks += 1
                res.commands.append((next_tick, {rid: (c.vx, c.wz) for rid, c in snap.commands.items()}))
                res.statuses.append((next_tick, snap.mode_status))
                if on_tick:
                    on_tick(snap)
                next_tick += period
            clock[0] = t
            if topic == "/vision/world_state":
                ws = _message_from_log("world_state", data)
                if ws is not None:
                    core.world_model.inject(ws, now=t)
                continue
            if topic.startswith("/robot/") and "/cmd/" in topic and topic.endswith("/cmd_vel"):
                rid = int(topic.split("/")[2])
                res.recorded.append((t, rid, float(data.get("vx", 0.0)), float(data.get("wz", 0.0))))
                continue
            mt = ROBOT_TOPIC.match(topic)
            if mt:
                rid, mtype = int(mt.group(1)), mt.group(2)
                msg = _message_from_log(mtype, data)
                if msg is None:
                    continue
                seqs[rid] = seqs.get(rid, -1) + 1
                t_ms = int(data.get("robot_t_ms") or 0)
                core.fleet._on_message(Envelope(msg, f"robot:{rid}", seqs[rid], t_ms), DISCARD_ADDR)
        res.duration_s = msgs[-1][1] - msgs[0][1]
    finally:
        core.close()
    return res
