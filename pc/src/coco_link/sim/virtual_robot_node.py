"""仮想ロボットノード: シミュレータ内の FirmwareModel を UDP で公開する.

実機 ESP32 の通信部 (docs/firmware_spec.md §7) と同じ振る舞い:
  - hello を 1 Hz で送る。operator 未確定の間は operator_host:operator_robot_port（実機は既定でブロードキャスト）、
    確定後はその operator へ unicast（ブロードキャストは Wi-Fi の最低レートで再送もないため）
  - 最後にメッセージをくれた送信元を operator として記憶し、telemetry をそこへ送る
  - operator から OPERATOR_TIMEOUT_S 何も届かなければ未確定に戻す（operator の再起動・PC の交代に追従）
"""

from __future__ import annotations

import time

from ..common.config import NetworkConfig
from ..net import Address, UdpEndpoint
from ..protocol import Envelope
from ..protocol import messages as m
from ..protocol.ports import sim_robot_port
from .engine import SimEngine
from .netem import ImpairedLink, NetImpairment

OPERATOR_TIMEOUT_S = 3.0     # docs/protocol.md §2.1


class VirtualRobotNode:
    def __init__(self, engine: SimEngine, robot_id: int, net: NetworkConfig, port: int | None = None,
                 impairment: NetImpairment | None = None):
        self.engine = engine
        self.robot_id = robot_id
        self.net = net
        self.operator: Address | None = None
        self._operator_rx_t = 0.0
        self.endpoint = UdpEndpoint(f"robot:{robot_id}", net.bind_host,
                                    sim_robot_port(robot_id, net.robot_port) if port is None else port,
                                    on_message=self._on_message, name=f"vrobot{robot_id}",
                                    auth_key=net.auth_key)
        self._hello_acc = 1.0
        self._telem_acc = 0.0
        # 通信劣化（L8）: 受信も送信も遅延・ロスさせる。無効なら素通り
        imp = impairment or NetImpairment()
        self.impaired = imp.enabled
        self._rx_link = ImpairedLink(imp, seed=robot_id * 2)
        self._tx_link = ImpairedLink(imp, seed=robot_id * 2 + 1)

    def start(self) -> VirtualRobotNode:
        self.endpoint.start()
        return self

    def close(self) -> None:
        self.endpoint.close()

    @property
    def port(self) -> int:
        return self.endpoint.port

    def _on_message(self, env: Envelope, addr: Address) -> None:
        if self.impaired:            # 劣化ありなら、届くのを遅らせる（update で処理）
            self._rx_link.submit((env, addr), time.monotonic())
            return
        self._handle(env, addr)

    def _send(self, msg: m.Message, addr: Address, t_ms: int | None) -> None:
        if self.impaired:
            self._tx_link.submit((msg, addr, t_ms), time.monotonic())
        else:
            self.endpoint.send(msg, addr, t_ms)

    def _handle(self, env: Envelope, addr: Address) -> None:
        self.operator = addr
        self._operator_rx_t = time.monotonic()
        replies = self.engine.deliver(self.robot_id, env.msg, addr)
        with self.engine.lock:
            robot = self.engine.robots.get(self.robot_id)
            t_ms = int(robot.firmware.t * 1000) & 0xFFFFFFFF if robot else None
        for reply in replies:
            self._send(reply, addr, t_ms)   # 実機同様、すべてロボット自身の時計で t_ms を付ける

    def update(self, dt: float) -> None:
        """シミュレーションループから呼ばれ、周期送信を行う."""
        if self.impaired:
            now = time.monotonic()
            for env, addr in self._rx_link.due(now):
                self._handle(env, addr)
            for msg, addr, t_ms in self._tx_link.due(now):
                self.endpoint.send(msg, addr, t_ms)
        with self.engine.lock:
            robot = self.engine.robots.get(self.robot_id)
            if robot is None:
                return
            fw = robot.firmware
            telem_hz = fw.params["telemetry_hz"]
            hello = fw.hello() if self._hello_acc + dt >= 1.0 else None
            self._telem_acc += dt
            telem = None
            if self._telem_acc >= 1.0 / telem_hz:
                self._telem_acc %= 1.0 / telem_hz
                telem = fw.telemetry()
            # 実機同様、t_ms はロボット自身の時計（テレメトリ値を取得した制御周期の時刻）
            t_ms = int(fw.t * 1000) & 0xFFFFFFFF
            owner_addr = fw.owner_addr      # 制御権を持つ operator がいればテレメトリはそこへ
        if self.operator is not None and time.monotonic() - self._operator_rx_t > OPERATOR_TIMEOUT_S:
            self.operator = None      # operator が居なくなった → 未確定に戻す
        self._hello_acc += dt
        if self._hello_acc >= 1.0:
            self._hello_acc = 0.0
            dest = self.operator or (self.net.operator_host, self.net.operator_robot_port)
            self._send(hello, dest, t_ms)
            if self.operator is not None:
                with self.engine.lock:     # 真値は送るときだけ作る（200 Hz で作らない）
                    robot = self.engine.robots.get(self.robot_id)
                    truth = m.SimTruth(values=robot.truth_dict()) if robot else None
                if truth is not None:
                    self._send(truth, self.operator, t_ms)
        dest_t = owner_addr or self.operator
        if telem is not None and dest_t is not None:
            self._send(telem, dest_t, t_ms)
