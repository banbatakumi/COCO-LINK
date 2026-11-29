"""通信品質タブ: ロボットごとの欠落率・RTT・到着間隔の揺らぎ・RSSI と、制御周期の統計 (PROJECT_REVIEW F4)."""

from __future__ import annotations

import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QAbstractItemView,
    QHeaderView,
    QLabel,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ...fleet.control_core import ControlCore

COLUMNS = ["ID", "受信数", "欠落率", "順序逆転", "RTT p50/p99 [ms]", "到着間隔の揺らぎ [ms]", "テレメトリ [Hz]",
           "RSSI [dBm]", "時計ずれ [s]", "送信元"]


def _f(v, fmt="{:.1f}"):
    return "-" if v is None else fmt.format(v)


class LinkPanel(QWidget):
    def __init__(self, core: ControlCore, parent=None):
        super().__init__(parent)
        self.core = core
        self.robot_id: int | None = None
        self.timing = QLabel()
        self.timing.setStyleSheet("font-family: monospace;")
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.plot = pg.PlotWidget(background="w")
        self.plot.setLabel("left", "RTT [ms] / RSSI+100 [dB]")
        self.plot.setLabel("bottom", "直近のサンプル")
        self.plot.addLegend()
        self.rtt_curve = self.plot.plot(pen=pg.mkPen("#1a5fb4", width=2), name="RTT")
        self.rssi_curve = self.plot.plot(pen=pg.mkPen("#e66100", width=2), name="RSSI + 100")
        lay = QVBoxLayout(self)
        lay.addWidget(QLabel("制御周期（直近 200 周期）"))
        lay.addWidget(self.timing)
        lay.addWidget(self.table, 1)
        self.plot_label = QLabel("ロボットを選ぶと RTT と RSSI の推移を表示")
        lay.addWidget(self.plot_label)
        lay.addWidget(self.plot, 1)
        self._ids: list[int] = []

    def set_robot(self, rid: int) -> None:
        self.robot_id = rid
        self.plot_label.setText(f"ロボット #{rid} の RTT と RSSI")

    def refresh(self) -> None:
        tm = self.core.snapshot.timing
        self.timing.setText(f"周期 平均 {tm.period_mean_ms:5.1f} ms  p99 {tm.period_p99_ms:5.1f} ms  "
                            f"最大 {tm.period_max_ms:5.1f} ms   処理 平均 {tm.tick_mean_ms:4.1f} ms  最大 {tm.tick_max_ms:4.1f} ms")
        with self.core.fleet.lock:
            proxies = dict(self.core.fleet.robots)
        ids = sorted(proxies)
        if ids != self._ids:
            self._ids = ids
            self.table.setRowCount(len(ids))
        for row, rid in enumerate(ids):
            p = proxies[rid]
            ls = p.link
            rtt50, rtt99 = ls.rtt_percentile(50), ls.rtt_percentile(99)
            cells = [
                f"#{rid}", str(ls.rx_msgs), f"{ls.loss_rate * 100:.1f} %", str(ls.reordered),
                f"{_f(rtt50)} / {_f(rtt99)}", _f(ls.jitter_ms()), f"{p.telemetry_hz:.0f}",
                str(ls.rssi[-1][1]) if ls.rssi else "-", _f(p.clock_offset, "{:+.3f}"), f"{p.addr[0]}:{p.addr[1]}",
            ]
            for col, text in enumerate(cells):
                item = self.table.item(row, col)
                if item is None:
                    item = QTableWidgetItem()
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    self.table.setItem(row, col, item)
                item.setText(text)
        p = proxies.get(self.robot_id) if self.robot_id is not None else None
        if p is not None:
            self.rtt_curve.setData(list(p.link.rtts))
            self.rssi_curve.setData([v + 100 for _, v in p.link.rssi])
