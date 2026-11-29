"""操作GUI メインウィンドウ."""

from __future__ import annotations

from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtGui import QAction, QGuiApplication, QKeyEvent, QKeySequence, QShortcut
from PySide6.QtWidgets import QLabel, QMainWindow, QPushButton, QSplitter, QTabWidget, QToolBar, QWidget

from ...fleet.control_core import ControlCore
from .field_view import OperatorFieldView
from .link_panel import LinkPanel
from .mode_panel import ModePanel
from .robot_table import RobotTable
from .teleop_panel import TeleopPanel


class OperatorWindow(QMainWindow):
    def __init__(self, core: ControlCore):
        super().__init__()
        self.core = core
        self.logger = None
        self.setWindowTitle("COCO-LINK Operator")
        self.resize(1400, 860)

        self.field = OperatorFieldView()
        self.table = RobotTable(core.fleet)
        self.mode_panel = ModePanel(core)
        self.teleop = TeleopPanel(core)
        self.tabs = QTabWidget()
        self.tabs.addTab(self.mode_panel, "モード")
        self.tabs.addTab(self.teleop, "手動操作")
        self.link_panel = LinkPanel(core)
        self.tabs.addTab(self.link_panel, "通信品質")
        self.tabs.setMinimumWidth(380)

        top = QSplitter(Qt.Orientation.Horizontal)
        top.addWidget(self.field)
        top.addWidget(self.tabs)
        top.setStretchFactor(0, 3)
        top.setStretchFactor(1, 1)
        main = QSplitter(Qt.Orientation.Vertical)
        main.addWidget(top)
        main.addWidget(self.table)
        main.setStretchFactor(0, 3)
        main.setStretchFactor(1, 1)
        self.setCentralWidget(main)
        self._build_toolbar()
        self.status = QLabel()
        self.statusBar().addWidget(self.status)

        self.field.robot_selected.connect(self._select_robot)
        self.table.robot_selected.connect(self._select_robot)
        self.field.field_clicked.connect(core.field_click)
        # キー入力はウィンドウ全体で拾う（入力欄にフォーカスがある時は除く）
        self._key_filter = _KeyFilter(self)
        self.field.installEventFilter(self._key_filter)
        self.table.installEventFilter(self._key_filter)
        # E-STOP はどこにフォーカスがあっても効くようにアプリ全体のショートカットにする (B4)
        self._estop_shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self._estop_shortcut.setContext(Qt.ShortcutContext.ApplicationShortcut)
        self._estop_shortcut.activated.connect(self.core.estop_all)
        # アプリが非アクティブになったら（Alt+Tab 等）押しっぱなしのキーを離す (B4)
        app = QGuiApplication.instance()
        if app is not None:
            app.applicationStateChanged.connect(self._app_state_changed)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(33)
        self._tick = 0

    def _build_toolbar(self) -> None:
        tb = QToolBar("main")
        tb.setMovable(False)
        self.addToolBar(tb)
        estop = QPushButton("■ 全台 E-STOP (Esc)")
        estop.setStyleSheet("background:#d00; color:white; font-weight:bold; padding:6px 16px; font-size:14px;")
        estop.clicked.connect(self.core.estop_all)
        tb.addWidget(estop)
        clear = QPushButton("E-STOP 解除")
        clear.setStyleSheet("padding:6px 10px;")
        clear.clicked.connect(self.core.clear_estop_all)
        tb.addWidget(clear)
        tb.addSeparator()
        safety = QAction("超音波セーフティ", self, checkable=True, checked=True)
        safety.toggled.connect(lambda v: setattr(self.core, "safety_enabled", v))
        tb.addAction(safety)
        person = QAction("人の近くで減速", self, checkable=True, checked=True)
        person.setToolTip("人（緑）の外周から 30 cm 以内では 0.15 m/s 以下にする（全モード）")
        person.toggled.connect(lambda v: setattr(self.core, "person_zone_enabled", v))
        tb.addAction(person)
        battery = QAction("バッテリー管理", self, checkable=True, checked=True)
        battery.setToolTip("電池が 4.4 V を下回ったロボットを隊形から外し、待機場所へ下げる")
        battery.toggled.connect(lambda v: setattr(self.core.battery, "active", v))
        tb.addAction(battery)
        trails = QAction("軌跡表示", self, checkable=True, checked=True)
        trails.toggled.connect(lambda v: setattr(self.field, "show_trails", v))
        tb.addAction(trails)
        self.toolbar = tb

    def attach_logger(self, logger) -> None:
        """MCAP ロガーと記録ボタンを付ける."""
        self.logger = logger
        act = QAction("● MCAP 記録", self, checkable=True)
        act.toggled.connect(self._toggle_record)
        self.toolbar.addSeparator()
        self.toolbar.addAction(act)
        self.record_action = act

    def _toggle_record(self, on: bool) -> None:
        if on:
            path = self.logger.start()
            self.statusBar().showMessage(f"記録開始: {path}", 5000)
        else:
            path = self.logger.stop()
            if path:
                self.statusBar().showMessage(f"保存しました: {path}", 8000)

    def add_tab(self, widget: QWidget, title: str) -> None:
        self.tabs.addTab(widget, title)

    def _select_robot(self, rid: int) -> None:
        self.field.selected = rid
        self.table.select_robot(rid)
        self.teleop.set_robot(rid)
        for i in range(self.tabs.count()):
            w = self.tabs.widget(i)
            if hasattr(w, "set_robot") and w is not self.teleop:
                w.set_robot(rid)

    def _app_state_changed(self, state) -> None:
        if state != Qt.ApplicationState.ApplicationActive:
            self.teleop.release_all()

    def changeEvent(self, e) -> None:
        if e.type() == QEvent.Type.ActivationChange and not self.isActiveWindow():
            self.teleop.release_all()
        super().changeEvent(e)

    def _refresh(self) -> None:
        snap = self.core.snapshot
        self.field.set_snapshot(snap)
        self._tick += 1
        if self._tick % 3 == 0:
            self.table.refresh(snap)
            self.mode_panel.refresh()
            if self.tabs.currentWidget() is self.link_panel:
                self.link_panel.refresh()
            n_conn = len(self.core.fleet.connected_ids())
            va = snap.world.vision_age
            vision = f"{va * 1000:.0f} ms 前" if va < 10 else "未受信"
            lat = snap.world.vision_latency_s
            warn = []
            if snap.estopped:
                warn.append("⚠ E-STOP 中" + (f"（未確認: {', '.join(f'#{r}' for r in snap.estop_pending)}）"
                                            if snap.estop_pending else "（全台停止を確認）"))
            if va < 10 and lat > 0.3:
                warn.append(f"⚠ ビジョン遅延 {lat * 1000:.0f} ms（カメラのバッファを確認）")
            if snap.mode_error:
                warn.append("⚠ " + snap.mode_error)
            retiring = sorted(self.core.battery.retiring)
            if retiring:
                warn.append("🔋 退避中: " + ", ".join(f"#{r}" for r in retiring))
            self.status.setText(
                f"制御 {snap.loop_hz:4.1f} Hz (p99 {snap.timing.period_p99_ms:.0f} ms)   接続 {n_conn} 台   "
                f"ビジョン {vision}   "
                f"受信ポート robot:{self.core.fleet.endpoint.port} vision:{self.core.world_model.endpoint.port}"
                + "".join("   " + w for w in warn)
                + (f"   ● 記録中 {self.logger.count} msgs" if getattr(self, "logger", None) and self.logger.recording
                   else "")
                + (f"   🌐 {self.web_url}" if getattr(self, "web_url", None) else ""))

    def closeEvent(self, e) -> None:
        self.timer.stop()
        super().closeEvent(e)


class _KeyFilter(QObject):
    def __init__(self, win: OperatorWindow):
        super().__init__(win)
        self.win = win

    def eventFilter(self, obj, event) -> bool:
        if event.type() == QEvent.Type.FocusOut:
            self.win.teleop.release_all()      # フォーカスが外れたら押しっぱなしを解除 (B4)
            return False
        if event.type() == QEvent.Type.KeyPress and isinstance(event, QKeyEvent):
            if not event.isAutoRepeat():
                return self.win.teleop.key_pressed(event.key())
            return True
        if event.type() == QEvent.Type.KeyRelease and isinstance(event, QKeyEvent):
            if not event.isAutoRepeat():
                self.win.teleop.key_released(event.key())
            return True
        return False
