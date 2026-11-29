"""ControlCore: 上位制御のメインループ（Qt 非依存スレッド）.

各周期で
  1. WorldModel からスナップショットを取得
  2. 実行中のモード / オーバーライド（システム同定）/ 手動操作 から指令を得る
  3. 優先度で調停:  E-STOP > 手動操作 > オーバーライド(同定) > モード
  4. 安全フィルタ（超音波による減速）を通して送信
GUI はこのクラスのメソッドを呼ぶだけで、ロボットへ直接は送らない。
"""

from __future__ import annotations

import contextlib
import copy
import logging
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any, Protocol

import numpy as np

from ..common.config import FieldConfig, NetworkConfig
from ..common.geometry import Vec2
from ..control.safety import limited_speed, person_speed_limit
from ..modes.base import Mode, RobotCommand, Visualization
from ..modes.registry import discover
from ..protocol import messages as m
from .battery_manager import BatteryManager
from .fleet_manager import FleetManager
from .world_model import World, WorldModel

log = logging.getLogger(__name__)

MANUAL_TIMEOUT_S = 0.3
LED_REFRESH_S = 2.0
ESTOP_BURST = 3              # E-STOP を押した瞬間の連送回数（1 パケット落ちても届くように, PROJECT_REVIEW L5）
ESTOP_BURST_GAP_S = 0.005
ESTOP_RESEND_S = 0.1         # E-STOP 中の再送周期
FORGET_AFTER_S = 60.0        # これ以上無受信のロボットは一覧から消す
MAX_TICK_HZ = 60.0           # ビジョン同期時の上限（world_state が詰まって届いても回しすぎない）


class Controller(Protocol):
    """モード以外に指令を出すもの（システム同定ランナーなど）.

    任意で `abort(reason)`（E-STOP 時に呼ばれる）と `idle_step(world)`（非アクティブ中も毎周期呼ばれる）を持てる。
    """

    active: bool

    def step(self, world: World, dt: float) -> dict[int, RobotCommand]: ...


@dataclass
class LoopTiming:
    """制御周期の実測統計（直近 200 周期, PROJECT_REVIEW L6）."""

    period_mean_ms: float = 0.0
    period_p99_ms: float = 0.0
    period_max_ms: float = 0.0
    tick_mean_ms: float = 0.0       # tick() 1 回の処理時間
    tick_max_ms: float = 0.0


@dataclass
class CoreSnapshot:
    world: World = field(default_factory=World)
    commands: dict[int, RobotCommand] = field(default_factory=dict)
    mode_name: str | None = None
    mode_status: str = ""
    viz: Visualization = field(default_factory=Visualization)
    estopped: bool = False
    estop_pending: list[int] = field(default_factory=list)   # E-STOP 中なのにまだ ESTOP を報告していないロボット
    loop_hz: float = 0.0
    timing: LoopTiming = field(default_factory=LoopTiming)
    mode_error: str = ""


class ControlCore:
    def __init__(self, net: NetworkConfig | None = None, fleet: FleetManager | None = None,
                 world_model: WorldModel | None = None, clock: Callable[[], float] = time.monotonic):
        self.net = net or NetworkConfig.load()
        self.clock = clock
        self.fleet = fleet or FleetManager(self.net, clock=clock)
        self.world_model = world_model or WorldModel(self.net, self.fleet, clock=clock)
        self.modes = discover()
        self.lock = threading.RLock()
        self.mode: Mode | None = None
        self.override: Controller | None = None
        self.estopped = False
        self.safety_enabled = True
        self.person_zone_enabled = True       # 人の近くでの速度制限 (F9)
        self.snapshot = CoreSnapshot()
        self.event_listeners: list[Callable[[str, dict[str, Any]], None]] = []
        self.tick_listeners: list[Callable[[CoreSnapshot], None]] = []   # 制御周期ごと（ロガー等）
        self._manual: dict[int, tuple[float, float, float]] = {}    # rid -> (vx, wz, 時刻)
        self._last_led: dict[int, tuple[tuple, float]] = {}
        self._thread: threading.Thread | None = None
        self._running = False
        self._last_tick: float | None = None
        self._last_ping = 0.0
        self._last_estop_tx = 0.0
        self._last_forget = 0.0
        self._mode_error = ""
        self._periods: deque[float] = deque(maxlen=200)
        self._tick_times: deque[float] = deque(maxlen=200)
        self._vision_event = threading.Event()
        self.world_model.listeners.append(lambda _ws, _now: self._vision_event.set())
        self.extra_filters: list[Callable[[World, dict[int, RobotCommand]], None]] = []  # 安全フィルタの追加先
        self.supervisors: list[Controller] = []    # モードより優先して一部のロボットを動かすもの（バッテリー管理など）
        try:
            docks = [Vec2(float(x), float(y)) for x, y in FieldConfig.load().docks]
        except (OSError, ValueError, TypeError):
            docks = []
        self.battery = BatteryManager(docks=docks)
        self.supervisors.append(self.battery)

    # ------------------------------------------------------------ ライフサイクル
    def start(self, thread: bool = True) -> ControlCore:
        self.fleet.start()
        self.world_model.start()
        if thread:
            self._running = True
            self._thread = threading.Thread(target=self._loop, name="control", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        with contextlib.suppress(Exception):
            self.stop_mode()
        self.fleet.close()
        self.world_model.close()

    def _loop(self) -> None:
        """制御ループ.

        sync_to_vision のときは world_state が届いた直後に tick する（ビジョンと制御の位相ずれによる
        平均半周期の待ちとビートをなくす, PROJECT_REVIEW L2）。ビジョンが来なくても control_hz で回り続ける。
        """
        period = 1.0 / self.net.control_hz
        min_dt = 1.0 / max(MAX_TICK_HZ, self.net.control_hz)
        last = time.monotonic() - period
        while self._running:
            deadline = last + period
            timeout = max(0.0, deadline - time.monotonic())
            if self.net.sync_to_vision:
                self._vision_event.wait(timeout)
                self._vision_event.clear()
            else:
                time.sleep(timeout)
            now = time.monotonic()
            if now - last < min_dt:
                time.sleep(min_dt - (now - last))
                now = time.monotonic()
            last = now
            try:
                self.tick()
            except Exception:
                log.exception("control tick failed")

    # ------------------------------------------------------------ GUI から呼ぶ API
    def start_mode(self, name: str, params: Any = None) -> Mode:
        self._mode_error = ""
        with self.lock:
            if self.mode is not None:
                self.stop_mode()
            mode = self.modes[name](params)
            mode.on_start(self.world_model.snapshot())
            self.mode = mode
        self._emit("mode_start", {"mode": name, "params": _params_dict(mode.params)})
        return mode

    def stop_mode(self) -> None:
        with self.lock:
            mode, self.mode = self.mode, None
        if mode is not None:
            self._send(mode.on_stop(self.world_model.snapshot()))
            self._emit("mode_stop", {"mode": mode.name})

    def update_mode_params(self, params: Any) -> None:
        with self.lock:
            if self.mode is not None:
                self.mode.update_params(params)
                self._emit("mode_params", {"mode": self.mode.name, "params": _params_dict(params)})

    def field_click(self, x: float, y: float) -> None:
        with self.lock:
            if self.mode is not None:
                self.mode.on_field_click(x, y)

    def set_manual(self, robot_id: int, vx: float, wz: float) -> None:
        """手動操作. 0.3 s 以内に再度呼ばれないと失効する（キーを離したら止まる）."""
        with self.lock:
            self._manual[robot_id] = (vx, wz, self.clock())

    def send_direct(self, robot_id: int | None, msg: m.Message) -> None:
        """LED・ブザー・パラメータなどを直接送る. robot_id=None なら全台."""
        if robot_id is None:
            self.fleet.send_all(msg)
        else:
            self.fleet.send(robot_id, msg)

    def estop_all(self) -> None:
        with self.lock:
            self.estopped = True
            self.mode = None
            override = self.override
        if override is not None and getattr(override, "active", False):
            if hasattr(override, "abort"):
                override.abort("E-STOP")     # 同定なら途中状態の片付け（テレメトリ周期を戻す等, B8）
            override.active = False
        for i in range(ESTOP_BURST):          # 1 パケット落ちても届くように連送 (L5)
            self.fleet.send_all(m.EStop(), only_connected=False)
            if i < ESTOP_BURST - 1:
                time.sleep(ESTOP_BURST_GAP_S)
        self._last_estop_tx = self.clock()
        self._emit("estop", {})

    def clear_estop_all(self) -> None:
        with self.lock:
            self.estopped = False
        self.fleet.send_all(m.ClearEStop(), only_connected=False)
        self._emit("clear_estop", {})

    def set_override(self, controller: Controller | None) -> None:
        with self.lock:
            self.override = controller

    # ------------------------------------------------------------ 制御周期
    def tick(self) -> CoreSnapshot:
        t_start = time.perf_counter()
        now = self.clock()
        dt = (now - self._last_tick) if self._last_tick is not None else 1.0 / self.net.control_hz
        if self._last_tick is not None:
            self._periods.append(dt)
        dt = min(max(dt, 1e-3), 0.5)
        self._last_tick = now
        world = self.world_model.snapshot()

        if now - self._last_ping > 1.0:
            self._last_ping = now
            self.fleet.ping_all()
        if now - self._last_forget > 5.0:
            self._last_forget = now
            self.fleet.forget_disconnected(FORGET_AFTER_S)

        to_send: dict[int, RobotCommand] = {}
        estop_tx = False
        with self.lock:
            cmds: dict[int, RobotCommand] = {}
            for sup in self.supervisors:        # 退避中のロボットに印を付け、モードの対象から外す
                cmds.update(sup.step(world, dt))
            mode = self.mode
            if self.estopped:
                cmds = {}
                if now - self._last_estop_tx > ESTOP_RESEND_S:  # 新しく繋がったロボットにも届くよう周期送信
                    self._last_estop_tx = now
                    estop_tx = True
            else:
                if mode is not None:
                    mode_cmds = self._step_mode(mode, world, dt)
                    mode = self.mode           # 例外で停止された場合は None
                    for rid, c in mode_cmds.items():
                        cmds.setdefault(rid, c)
                if self.override is not None:
                    if self.override.active:
                        cmds.update(self.override.step(world, dt))
                    elif hasattr(self.override, "idle_step"):
                        self.override.idle_step(world)
                for rid, (vx, wz, t) in list(self._manual.items()):
                    if now - t < MANUAL_TIMEOUT_S:
                        cmds[rid] = RobotCommand(vx=vx, wz=wz)
                    else:
                        del self._manual[rid]
                        cmds.setdefault(rid, RobotCommand())    # 離した瞬間に停止指令
                self._apply_safety(world, cmds)
                to_send = cmds
            estop_pending = [rid for rid, r in world.robots.items()
                             if self.estopped and r.connected and r.state != m.STATE_ESTOP]
            # viz はモードが毎周期書き換えるのでコピーを渡す（GUI スレッドとの競合を防ぐ, B7）
            self.snapshot = CoreSnapshot(
                world=world, commands=cmds, mode_name=mode.name if mode else None,
                mode_status=mode.status if mode else "", viz=copy.deepcopy(mode.viz) if mode else Visualization(),
                estopped=self.estopped, estop_pending=estop_pending, loop_hz=1.0 / dt, timing=self._timing(),
                mode_error=self._mode_error)
        # 送信はロックの外で（GUI からの set_manual 等を待たせない, O7）
        if estop_tx:
            self.fleet.send_all(m.EStop())
        if to_send:
            self._send(to_send)
        self._tick_times.append(time.perf_counter() - t_start)
        for fn in list(self.tick_listeners):
            fn(self.snapshot)
        return self.snapshot

    def _step_mode(self, mode: Mode, world: World, dt: float) -> dict[int, RobotCommand]:
        """モードの step. 例外が出たらモードを止め、他の処理（手動操作・E-STOP）は続ける (B9)."""
        try:
            return mode.step(world, dt)
        except Exception as e:
            log.exception("mode %s failed; stopping it", mode.name)
            self.mode = None
            self._mode_error = f"{mode.name} が異常終了しました: {type(e).__name__}: {e}"
            self._emit("mode_error", {"mode": mode.name, "error": str(e)})
            return {rid: RobotCommand() for rid in world.usable_robots()}

    def _timing(self) -> LoopTiming:
        if not self._periods:
            return LoopTiming()
        p = np.array(self._periods) * 1000.0
        t = np.array(self._tick_times) * 1000.0 if self._tick_times else np.zeros(1)
        return LoopTiming(period_mean_ms=float(p.mean()), period_p99_ms=float(np.percentile(p, 99)),
                          period_max_ms=float(p.max()), tick_mean_ms=float(t.mean()), tick_max_ms=float(t.max()))

    def _apply_safety(self, world: World, cmds: dict[int, RobotCommand]) -> None:
        if self.safety_enabled:
            for rid, c in cmds.items():
                r = world.robots.get(rid)
                if r is not None and c.safety and c.wheel is None:
                    c.vx = limited_speed(c.vx, r.us_front, r.us_rear, c.us_stop_dist, c.us_slow_dist)
        if self.person_zone_enabled and world.persons:
            persons = [(Vec2(p.x, p.y), p.r) for p in world.persons]
            for rid, c in cmds.items():
                r = world.robots.get(rid)
                if r is not None and r.pose is not None and c.wheel is None:
                    c.vx = person_speed_limit(r.pose, c.vx, persons)
        for f in list(self.extra_filters):
            f(world, cmds)

    def _send(self, cmds: dict[int, RobotCommand]) -> None:
        now = self.clock()
        for rid, c in cmds.items():
            if c.wheel is not None:
                self.fleet.send(rid, m.CmdWheel(left=c.wheel[0], right=c.wheel[1]))
            else:
                self.fleet.send(rid, m.CmdVel(vx=c.vx, wz=c.wz))
            if c.led is not None:
                last = self._last_led.get(rid)
                if last is None or last[0] != c.led or now - last[1] > LED_REFRESH_S:
                    r, g, b, pattern = c.led
                    self.fleet.send(rid, m.SetLed(r=r, g=g, b=b, pattern=pattern, period_ms=800))
                    self._last_led[rid] = (c.led, now)
            if c.buzzer is not None:
                if isinstance(c.buzzer, str):
                    self.fleet.send(rid, m.Buzzer(melody=c.buzzer))
                else:
                    self.fleet.send(rid, m.Buzzer(freq_hz=float(c.buzzer), dur_ms=150))

    def _emit(self, kind: str, data: dict[str, Any]) -> None:
        for fn in list(self.event_listeners):
            fn(kind, data)


def _params_dict(params: Any) -> dict[str, Any]:
    from dataclasses import asdict, is_dataclass
    return asdict(params) if is_dataclass(params) else {}
