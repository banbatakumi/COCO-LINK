"""同定試験中に記録するデータ.

時刻の扱い:
  - テレメトリはロボット自身の時刻 t_ms（制御周期に同期しており、Wi-Fi の遅延揺らぎを含まない）で解析する
  - ビジョンとテレメトリの時刻合わせは行わず、「静止区間の平均」どうしを比べる設計にしている
    （時刻同期が不要になり、実機で頑健）
  - UDP なので届く順序が入れ替わったり重複したりする。解析に使うときは t_robot の順に並べ、重複を除く
各サンプルには受信時点の試験フェーズ名 `phase` を付ける。
"""

from __future__ import annotations

import threading
from dataclasses import dataclass, field

import numpy as np


@dataclass
class TelemetrySample:
    t_robot: float      # ロボット時刻 [s]
    t_rx: float         # operator 受信時刻 [s]
    phase: str
    theta_l: float      # 車輪累積角 [rad]
    theta_r: float
    wl: float           # ファーム推定角速度 [rad/s]（LPF 付き）
    wr: float
    duty_l: float       # 実際に出していた duty
    duty_r: float
    gz: float
    batt_v: float


@dataclass
class VisionSample:
    t_rx: float
    phase: str
    x: float
    y: float
    th: float


@dataclass
class Recording:
    robot_id: int
    telemetry: list[TelemetrySample] = field(default_factory=list)
    vision: list[VisionSample] = field(default_factory=list)
    lock: threading.Lock = field(default_factory=threading.Lock, repr=False)
    _ordered: tuple[int, list[TelemetrySample]] = field(default=(-1, []), repr=False)   # (件数, 整列済み)

    def ordered_telemetry(self) -> list[TelemetrySample]:
        """ロボット時刻の順に並べ、同じ時刻の重複を除いたテレメトリ (PROJECT_REVIEW B15)."""
        with self.lock:
            n = len(self.telemetry)
            if self._ordered[0] == n:          # 件数が変わっていなければ前回の結果を使う
                return self._ordered[1]
            xs = sorted(self.telemetry, key=lambda s: s.t_robot)
        out: list[TelemetrySample] = []
        for s in xs:
            if not out or s.t_robot > out[-1].t_robot:
                out.append(s)
        self._ordered = (n, out)
        return out

    def tel_array(self, attr: str, phase_prefix: str | None = None) -> np.ndarray:
        return np.array([getattr(s, attr) for s in self.ordered_telemetry()
                         if phase_prefix is None or s.phase.startswith(phase_prefix)], dtype=float)

    def tel_in(self, phase: str, tail: float = 1.0) -> list[TelemetrySample]:
        """フェーズ phase のサンプルのうち、後半 tail（割合）だけ."""
        xs = [s for s in self.ordered_telemetry() if s.phase == phase]
        return xs[int(len(xs) * (1 - tail)):]

    def vis_in(self, phase: str, tail: float = 1.0) -> list[VisionSample]:
        with self.lock:
            xs = [s for s in self.vision if s.phase == phase]
        return xs[int(len(xs) * (1 - tail)):]

    def vis_between(self, first_phase: str, last_phase: str) -> list[VisionSample]:
        """first_phase の開始から last_phase の終了まで（途中のフェーズを含む）."""
        with self.lock:
            xs = list(self.vision)
        idx = [i for i, s in enumerate(xs) if s.phase in (first_phase, last_phase)]
        return xs[idx[0]: idx[-1] + 1] if idx else []

    def tel_between(self, first_phase: str, last_phase: str) -> list[TelemetrySample]:
        xs = self.ordered_telemetry()
        idx = [i for i, s in enumerate(xs) if s.phase in (first_phase, last_phase)]
        return xs[idx[0]: idx[-1] + 1] if idx else []
