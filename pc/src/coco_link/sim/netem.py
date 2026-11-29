"""シミュレータのネットワーク劣化（遅延・揺らぎ・パケットロス・重複）の注入 (PROJECT_REVIEW L8).

実機の Wi-Fi で起きることをシミュレータで再現し、遅延対策や異常系（同定中の通信断など）を
pytest で確かめられるようにする。Linux の tc netem と同じ考え方の簡易版。

    ImpairedLink(NetImpairment(latency_ms=30, jitter_ms=20, loss=0.05))

送るものを `submit(item, now)` で預けると、遅延後に `due(now)` で取り出せる。
揺らぎ（jitter）があると順序が入れ替わることがある（実際の Wi-Fi でも再送で起きる）。
"""

from __future__ import annotations

import heapq
import random
import threading
from dataclasses import dataclass
from typing import Any


@dataclass
class NetImpairment:
    latency_ms: float = 0.0      # 片道の平均遅延
    jitter_ms: float = 0.0       # 遅延の揺らぎ（一様乱数 ±jitter）
    loss: float = 0.0            # パケットを捨てる確率 [0, 1]
    duplicate: float = 0.0       # 同じパケットを 2 回届ける確率

    @property
    def enabled(self) -> bool:
        return self.latency_ms > 0 or self.jitter_ms > 0 or self.loss > 0 or self.duplicate > 0

    @classmethod
    def from_dict(cls, d: dict | None) -> NetImpairment:
        d = d or {}
        return cls(**{k: float(d[k]) for k in ("latency_ms", "jitter_ms", "loss", "duplicate") if k in d})


class ImpairedLink:
    """片方向の劣化リンク（スレッド安全）."""

    def __init__(self, imp: NetImpairment, seed: int = 0):
        self.imp = imp
        self.rng = random.Random(seed)
        self._heap: list[tuple[float, int, Any]] = []
        self._n = 0
        self._lock = threading.Lock()
        self.dropped = 0

    def submit(self, item: Any, now: float) -> None:
        with self._lock:
            if self.rng.random() < self.imp.loss:
                self.dropped += 1
                return
            copies = 2 if self.rng.random() < self.imp.duplicate else 1
            for _ in range(copies):
                d = self.imp.latency_ms + self.rng.uniform(-self.imp.jitter_ms, self.imp.jitter_ms)
                heapq.heappush(self._heap, (now + max(0.0, d) / 1000.0, self._n, item))
                self._n += 1

    def due(self, now: float) -> list[Any]:
        out = []
        with self._lock:
            while self._heap and self._heap[0][0] <= now:
                out.append(heapq.heappop(self._heap)[2])
        return out

    def __len__(self) -> int:
        return len(self._heap)
