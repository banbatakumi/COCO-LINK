"""MCAP ログから通信・応答の遅延を集計する（tools/latency_report.py から使う）.

時刻はすべて operator 側の記録時刻（UNIX 時刻）。ロボットの時計は使わないので、
「指令 → 応答」には telemetry が戻ってくる片道分も含まれる（目安として RTT/2 を引ける）。
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass, field

import numpy as np

STOP_EPS = 1e-3          # これ以下の cmd_vel は「停止指令」とみなす
REST_W = 0.5             # [rad/s] これ以下の車輪角速度は「止まっている」とみなす
APPLIED_EPS = 0.01       # [duty] これを超えたら「出力が出た」とみなす
MOTION_W = 2.0           # [rad/s] これを超えたら「車輪が回り始めた」とみなす
MAX_WAIT_S = 1.0         # 応答がこれより遅ければ対応付けない


@dataclass
class LatencyStats:
    rtt_ms: list[float] = field(default_factory=list)            # ping → pong
    vision_latency_ms: list[float] = field(default_factory=list)  # world_state.latency_ms（ビジョン側の推定）
    vision_interval_ms: list[float] = field(default_factory=list)  # world_state の受信間隔
    cmd_interval_ms: list[float] = field(default_factory=list)    # cmd_vel の送信間隔
    to_applied_ms: list[float] = field(default_factory=list)      # 発進指令 → duty が出た telemetry の受信
    to_motion_ms: list[float] = field(default_factory=list)       # 発進指令 → 車輪が回り始めた telemetry の受信
    rssi_dbm: list[float] = field(default_factory=list)           # telemetry の rssi
    owd_var_ms: list[float] = field(default_factory=list)         # 片道遅延の揺らぎ（受信時刻 − ロボット時刻, 最小値基準）
    telemetry_rx: int = 0
    telemetry_expected: int = 0                                    # ロボット時刻の間隔から推定した送信数

    @property
    def telemetry_loss(self) -> float | None:
        """telemetry の損失率（ロボット時刻の間隔の中央値を送信周期とみなして推定）."""
        if self.telemetry_expected <= 0:
            return None
        return max(0.0, 1.0 - self.telemetry_rx / self.telemetry_expected)


def analyze(records: Iterable[tuple[str, float, dict]], robot_id: int) -> LatencyStats:
    """read_mcap の出力 (topic, t, data) から 1 台分の遅延を集計する."""
    st = LatencyStats()
    pings: dict[int, float] = {}
    last_ws_t: float | None = None
    last_cmd: tuple[float, float, float] | None = None      # (t, vx, wz)
    resting = True
    pending: list[tuple[float, bool, bool]] = []             # (発進時刻, applied 未検出, motion 未検出)
    pre = f"/robot/{robot_id}/"
    tel_t: list[tuple[float, float]] = []                    # (受信時刻[s], ロボット時刻[ms])
    for topic, t, d in records:
        if topic == "/vision/world_state":
            st.vision_latency_ms.append(float(d.get("latency_ms", 0.0)))
            if last_ws_t is not None:
                st.vision_interval_ms.append((t - last_ws_t) * 1000.0)
            last_ws_t = t
        elif topic == pre + "cmd/ping":
            pings[d["nonce"]] = t
        elif topic == pre + "pong":
            t0 = pings.pop(d.get("nonce"), None)
            if t0 is not None:
                st.rtt_ms.append((t - t0) * 1000.0)
        elif topic == pre + "cmd/cmd_vel":
            vx, wz = float(d["vx"]), float(d["wz"])
            if last_cmd is not None:
                st.cmd_interval_ms.append((t - last_cmd[0]) * 1000.0)
                was_stop = abs(last_cmd[1]) < STOP_EPS and abs(last_cmd[2]) < STOP_EPS
                if was_stop and not (abs(vx) < STOP_EPS and abs(wz) < STOP_EPS) and resting:
                    pending.append((t, True, True))
            last_cmd = (t, vx, wz)
        elif topic == pre + "telemetry":
            enc, ap = d.get("enc", {}), d.get("applied", {})
            w = max(abs(enc.get("wl", 0.0)), abs(enc.get("wr", 0.0)))
            duty = max(abs(ap.get("left", 0.0)), abs(ap.get("right", 0.0)))
            resting = w < REST_W
            st.telemetry_rx += 1
            if "rssi" in d:
                st.rssi_dbm.append(float(d["rssi"]))
            if d.get("robot_t_ms") is not None:
                tel_t.append((t, float(d["robot_t_ms"])))
            keep = []
            for t0, need_ap, need_mo in pending:
                if t - t0 > MAX_WAIT_S:
                    continue
                if need_ap and duty > APPLIED_EPS:
                    st.to_applied_ms.append((t - t0) * 1000.0)
                    need_ap = False
                if need_mo and w > MOTION_W:
                    st.to_motion_ms.append((t - t0) * 1000.0)
                    need_mo = False
                if need_ap or need_mo:
                    keep.append((t0, need_ap, need_mo))
            pending = keep
    if len(tel_t) >= 3:
        a = np.asarray(tel_t)
        robot_ms = np.unwrap(a[:, 1], period=2.0 ** 32)       # uint32 の巻き戻り
        off = a[:, 0] * 1000.0 - robot_ms                       # 時計の差 + 片道遅延
        st.owd_var_ms = list(off - off.min())                   # 最も速く届いたものを基準にした遅れ
        period = float(np.median(np.diff(robot_ms)))
        if period > 0:
            st.telemetry_expected = int(round((robot_ms[-1] - robot_ms[0]) / period)) + 1
    return st


def summarize(values: list[float], unit: str = "ms") -> str:
    if not values:
        return "データなし"
    a = np.asarray(values)
    return (f"n={a.size:4d}  中央値 {np.median(a):6.1f}  平均 {a.mean():6.1f}  "
            f"p95 {np.percentile(a, 95):6.1f}  最小 {a.min():6.1f}  最大 {a.max():6.1f} {unit}")
