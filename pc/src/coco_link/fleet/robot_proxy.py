"""operator 側から見た 1 台のロボット（実機でも仮想でも同じ）."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from ..net import Address
from ..protocol import messages as m


@dataclass(frozen=True, slots=True)
class OdomSample:
    """オドメトリ積分用のテレメトリ 1 件."""

    t: float            # センサ取得時刻を operator の時計に直したもの [s]（時刻同期前は受信時刻）
    left_rad: float     # 車輪の累積回転角 [rad]
    right_rad: float
    wl: float           # 車輪角速度 [rad/s]
    wr: float


@dataclass
class LinkStats:
    """通信品質の統計（操作GUIの「通信品質」タブで表示, PROJECT_REVIEW F4）."""

    rx_msgs: int = 0               # このロボットから受信したメッセージ数（全種類）
    lost: int = 0                 # seq の飛びから数えた欠落数
    reordered: int = 0            # seq が戻った（順序逆転・重複）数
    last_seq: int | None = None
    intervals: deque = field(default_factory=lambda: deque(maxlen=200))   # テレメトリ到着間隔 [s]
    rtts: deque = field(default_factory=lambda: deque(maxlen=200))        # RTT [ms]
    rssi: deque = field(default_factory=lambda: deque(maxlen=200))        # (時刻, dBm)

    def on_seq(self, seq: int) -> None:
        self.rx_msgs += 1
        if self.last_seq is not None:
            d = (seq - self.last_seq) & 0xFFFFFFFF
            if d == 0 or d > 0x7FFFFFFF:      # 重複 or 逆戻り
                self.reordered += 1
                return
            if d > 1:      # ロボットの seq は全メッセージ共通の通し番号なので、飛んだ分が欠落
                self.lost += d - 1
        self.last_seq = seq

    @property
    def loss_rate(self) -> float:
        n = self.rx_msgs + self.lost
        return self.lost / n if n else 0.0

    def rtt_percentile(self, q: float) -> float | None:
        return float(np.percentile(list(self.rtts), q)) if self.rtts else None

    def jitter_ms(self) -> float | None:
        """到着間隔の標準偏差 [ms]."""
        return float(np.std(list(self.intervals)) * 1000.0) if len(self.intervals) > 2 else None


@dataclass
class RobotProxy:
    robot_id: int
    addr: Address
    hello: m.Hello | None = None
    telemetry: m.Telemetry | None = None
    params: dict[str, float] = field(default_factory=dict)
    sim_truth: dict[str, float] | None = None     # シミュレータのみ
    last_rx: float = 0.0
    last_telemetry_t: float = 0.0
    rtt_ms: float | None = None
    clock_offset: float | None = None   # ロボット時計 - operator 時計 [s]（ping/pong から推定, PROJECT_REVIEW L4）
    link: LinkStats = field(default_factory=LinkStats)
    odom: deque = field(default_factory=lambda: deque(maxlen=200))      # OdomSample（約 2〜4 s 分）
    _telem_times: deque = field(default_factory=lambda: deque(maxlen=50))
    _sync: deque = field(default_factory=lambda: deque(maxlen=20))       # (rtt [s], offset [s])

    @property
    def telemetry_hz(self) -> float:
        ts = self._telem_times
        if len(ts) < 2 or ts[-1] == ts[0]:
            return 0.0
        return (len(ts) - 1) / (ts[-1] - ts[0])

    def is_connected(self, now: float, timeout: float = 2.0) -> bool:
        return now - self.last_rx < timeout

    @property
    def state(self) -> str:
        return self.telemetry.state if self.telemetry else "-"

    @property
    def is_simulated(self) -> bool:
        """表示用。制御ロジックではこの値で分岐しないこと（CLAUDE.md ルール1）."""
        return self.sim_truth is not None

    def add_clock_sample(self, t_send: float, t_recv: float, t_robot: float) -> None:
        """ping/pong 1 往復から時計のずれを推定する（NTP と同じ考え方）.

        ロボットが pong を作った時刻は往復の中間とみなす: offset = t_robot - (t_send + t_recv) / 2。
        往復時間が最小のサンプルほど「中間」の仮定が正しいので、直近 20 回のうち RTT 最小のものを採用する。
        """
        self._sync.append((t_recv - t_send, t_robot - (t_send + t_recv) / 2.0))
        self.clock_offset = min(self._sync)[1]

    def robot_to_local(self, t_robot: float, fallback: float) -> float:
        """ロボット時刻 [s] を operator の時刻に直す. 未同期なら fallback（受信時刻）."""
        return fallback if self.clock_offset is None else t_robot - self.clock_offset
