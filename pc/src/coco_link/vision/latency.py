"""end-to-end 遅延の計測（PROJECT_REVIEW F5）.

「operator が LED 点灯指令を送ってから、カメラ画像で LED が明るくなるまで」の時間を測る。
これは 指令の Wi-Fi 遅延 + ファームの処理 + カメラの露光・転送・バッファ遅延 の合計で、
ビジョンの `camera_latency_ms`（撮像から read() が返るまでの遅延の見積もり）を実測値に置き換える根拠になる。

計測の流れ（tools/measure_latency.py）:
  1. ロボットの ArUco マーカーの周り（LED がある範囲）の明るさを毎フレーム測る
  2. LED を消す → 落ち着いたら点ける、を繰り返し、指令の送信時刻を記録
  3. 送信時刻のあとで明るさが「消灯時と点灯時の中間」を初めて超えたフレームの時刻との差を遅延とする
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


def ring_brightness(gray: np.ndarray, center: tuple[float, float], r_in: float, r_out: float) -> float:
    """center のまわりの円環（マーカーを除き LED を含む範囲）の平均輝度."""
    h, w = gray.shape
    mask = np.zeros((h, w), np.uint8)
    c = (int(round(center[0])), int(round(center[1])))
    cv2.circle(mask, c, int(round(r_out)), 255, -1)
    cv2.circle(mask, c, int(round(r_in)), 0, -1)
    vals = gray[mask > 0]
    return float(vals.mean()) if vals.size else 0.0


@dataclass
class LatencyResult:
    samples_ms: list[float]

    @property
    def n(self) -> int:
        return len(self.samples_ms)

    def summary(self) -> str:
        if not self.samples_ms:
            return "計測できませんでした（LED の明るさの変化が見えない）"
        a = np.array(self.samples_ms)
        return (f"n={self.n}  中央値 {np.median(a):.1f} ms  平均 {a.mean():.1f} ms  "
                f"最小 {a.min():.1f} ms  最大 {a.max():.1f} ms  p90 {np.percentile(a, 90):.1f} ms")


def step_latencies(times: list[float], brightness: list[float], commands: list[float],
                   min_contrast: float = 10.0) -> LatencyResult:
    """点灯指令の時刻 commands と、明るさの時系列 (times, brightness) から遅延 [ms] を求める.

    各指令について、指令直前 0.2 s の明るさ（消灯時）と、指令の 0.3〜0.6 s 後の明るさ（点灯時）の中間を閾値とし、
    指令後に初めて閾値を超えたフレームの時刻との差をとる。コントラストが min_contrast 未満の回は捨てる。
    """
    t = np.asarray(times, dtype=float)
    b = np.asarray(brightness, dtype=float)
    out: list[float] = []
    for tc in commands:
        before = b[(t >= tc - 0.2) & (t < tc)]
        after = b[(t >= tc + 0.3) & (t < tc + 0.6)]
        if before.size == 0 or after.size == 0:
            continue
        lo, hi = float(np.median(before)), float(np.median(after))
        if hi - lo < min_contrast:
            continue
        thr = (lo + hi) / 2.0
        idx = np.nonzero((t >= tc) & (b > thr))[0]
        if idx.size:
            out.append((t[idx[0]] - tc) * 1000.0)
    return LatencyResult(out)
