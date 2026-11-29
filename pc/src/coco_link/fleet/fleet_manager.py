"""FleetManager: hello で接続ロボットを発見し、テレメトリを集め、指令を送る."""

from __future__ import annotations

import logging
import random
import threading
import time
from collections.abc import Callable

from ..common.config import NetworkConfig
from ..net import Address, UdpEndpoint
from ..protocol import Envelope
from ..protocol import messages as m
from .robot_proxy import OdomSample, RobotProxy

log = logging.getLogger(__name__)

# (direction "rx"/"tx", robot_id, message, operator のモノトニック時刻 [s], 送信者の t_ms（tx は None）)
MessageListener = Callable[[str, int, m.Message, float, int | None], None]


class FleetManager:
    def __init__(self, net: NetworkConfig, port: int | None = None, clock: Callable[[], float] = time.monotonic):
        self.net = net
        self.clock = clock
        self.lock = threading.RLock()
        self.robots: dict[int, RobotProxy] = {}
        self.listeners: list[MessageListener] = []
        self.endpoint = UdpEndpoint("op", net.bind_host, net.operator_robot_port if port is None else port,
                                    on_message=self._on_message, name="fleet", auth_key=net.auth_key)
        self._pings: dict[int, tuple[int, float]] = {}
        # 制御権 (docs/protocol.md §2.2): operator ごとのランダムな番号。ロボットはこれを持つ operator の指令だけ受ける
        self.session = random.getrandbits(31) | 1
        # ID 割当 (F11): hello を MAC ごとに覚える。同じ ID を複数の MAC が名乗っていたら重複
        self.hellos: dict[str, tuple[int, Address, float]] = {}

    def start(self) -> FleetManager:
        self.endpoint.start()
        return self

    def close(self) -> None:
        self.endpoint.close()

    # ------------------------------------------------------------ 受信
    def _on_message(self, env: Envelope, addr: Address) -> None:
        msg = env.msg
        rid = msg.robot_id if isinstance(msg, m.Hello | m.Telemetry) else env.robot_id
        if rid is None:
            return
        if env.robot_id is not None and env.robot_id != rid:
            # src の ID と本文の robot_id が食い違う（欠落して既定値 0 になった等）→ 信用できないので捨てる
            log.debug("drop %s: src %s != robot_id %d", msg.TYPE, env.src, rid)
            return
        now = self.clock()
        new_robot = False
        with self.lock:
            proxy = self.robots.get(rid)
            if proxy is None:
                if not isinstance(msg, m.Hello | m.Telemetry):
                    return
                proxy = RobotProxy(rid, addr)
                self.robots[rid] = proxy
                log.info("robot %d discovered at %s:%d", rid, *addr)
                new_robot = True
            proxy.addr = addr       # IP が変わっても追従
            proxy.link.on_seq(env.seq)
            proxy.last_rx = now
            if isinstance(msg, m.Hello):
                proxy.hello = msg
                if msg.mac:
                    self.hellos[msg.mac] = (rid, addr, now)
            elif isinstance(msg, m.Telemetry):
                if proxy._telem_times:
                    proxy.link.intervals.append(now - proxy._telem_times[-1])
                proxy.link.rssi.append((now, msg.rssi))
                proxy.telemetry = msg
                proxy.last_telemetry_t = now
                proxy._telem_times.append(now)
                e = msg.enc
                t_local = proxy.robot_to_local(env.t_ms / 1000.0, now)
                if not proxy.odom or t_local > proxy.odom[-1].t:     # 順序が逆転したものは積分に使わない
                    proxy.odom.append(OdomSample(t_local, e.left_rad, e.right_rad, e.wl, e.wr))
            elif isinstance(msg, m.Params):
                proxy.params = dict(msg.values)
            elif isinstance(msg, m.SimTruth):
                proxy.sim_truth = dict(msg.values)
            elif isinstance(msg, m.Pong):
                sent = self._pings.get(rid)
                if sent and sent[0] == msg.nonce:
                    proxy.rtt_ms = (now - sent[1]) * 1000.0
                    proxy.link.rtts.append(proxy.rtt_ms)
                    # pong の t_ms はロボットが返信を作った時刻 → 時計のずれを推定 (PROJECT_REVIEW L4)
                    first_sync = proxy.clock_offset is None
                    proxy.add_clock_sample(sent[1], now, env.t_ms / 1000.0)
                    if first_sync:
                        proxy.odom.clear()      # 時刻の基準が変わるので、受信時刻で記録した分は捨てる
        if new_robot:
            self.send(rid, m.Claim(session=self.session))     # 見つけたらすぐ制御権を取りに行く
        for fn in list(self.listeners):
            fn("rx", rid, msg, now, env.t_ms)

    # ------------------------------------------------------------ 送信
    def send(self, robot_id: int, msg: m.Message) -> bool:
        with self.lock:
            proxy = self.robots.get(robot_id)
            addr = proxy.addr if proxy else None
        if addr is None:
            return False
        ok = self.endpoint.send(msg, addr)
        if ok:
            now = self.clock()
            for fn in list(self.listeners):
                fn("tx", robot_id, msg, now, None)
        return ok

    def send_all(self, msg: m.Message, only_connected: bool = True) -> None:
        for rid in self.connected_ids() if only_connected else list(self.robots):
            self.send(rid, msg)

    def ping_all(self) -> None:
        """1 Hz: RTT・時計ずれの計測と、制御権の維持（ロボットは 3 s 何も来ないと制御権を手放す）."""
        now = self.clock()
        for rid in self.connected_ids():
            nonce = random.getrandbits(31)
            self._pings[rid] = (nonce, now)
            self.send(rid, m.Ping(nonce=nonce))
            self.send(rid, m.Claim(session=self.session))

    def force_claim(self, robot_id: int) -> None:
        """他の operator が持っている制御権を奪う（GUI の「制御権を取る」）."""
        self.send(robot_id, m.Claim(session=self.session, force=True))

    def owned_by_other(self, robot_id: int) -> bool:
        p = self.get(robot_id)
        return bool(p and p.telemetry and p.telemetry.owner not in (0, self.session))

    # ------------------------------------------------------------ ID 割当 (F11)
    def id_conflicts(self, window_s: float = 5.0) -> dict[int, list[str]]:
        """直近 window_s 秒に、同じ robot_id を名乗った MAC が 2 つ以上あるもの."""
        now = self.clock()
        by_id: dict[int, list[str]] = {}
        with self.lock:
            for mac, (rid, _addr, t) in self.hellos.items():
                if now - t < window_s:
                    by_id.setdefault(rid, []).append(mac)
        return {rid: sorted(macs) for rid, macs in by_id.items() if len(macs) > 1}

    def assign_id(self, mac: str, new_id: int) -> bool:
        """MAC で指定したロボットに新しい robot_id を書き込む（ロボットの再起動後に反映, spec §8）.

        ID が重複していると RobotProxy が 1 つにまとまってしまうので、hello の送信元アドレスへ直接送る。
        """
        with self.lock:
            entry = self.hellos.get(mac)
        if entry is None:
            return False
        _rid, addr, _t = entry
        self.endpoint.send(m.Claim(session=self.session), addr)
        return self.endpoint.send(m.SetParam(key="robot_id", value=float(new_id)), addr)

    def request_params(self, robot_id: int) -> None:
        self.send(robot_id, m.GetParams())

    # ------------------------------------------------------------ 参照
    def connected_ids(self) -> list[int]:
        now = self.clock()
        with self.lock:
            return sorted(rid for rid, p in self.robots.items() if p.is_connected(now, self.net.disconnect_timeout_s))

    def get(self, robot_id: int) -> RobotProxy | None:
        with self.lock:
            return self.robots.get(robot_id)

    def forget_disconnected(self, older_than_s: float = 30.0) -> None:
        now = self.clock()
        with self.lock:
            for rid in [r for r, p in self.robots.items() if now - p.last_rx > older_than_s]:
                del self.robots[rid]
