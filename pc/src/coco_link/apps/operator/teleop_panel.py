"""動作試験用の手動操作パネル（キーボード走行・LED・ブザー・パラメータ）."""

from __future__ import annotations

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QCheckBox,
    QColorDialog,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from ...fleet.control_core import ControlCore
from ...protocol import messages as m

KEY_HELP = ("<b>キー操作</b>（フィールドビューにフォーカス）<br>"
            "W/↑: 前進　S/↓: 後退　A/←: 左旋回　D/→: 右旋回<br>"
            "Space: 停止　Esc: 全台 E-STOP（どの画面でも効く）<br>"
            "ウィンドウから離れると（Alt+Tab 等）自動で停止")


class TeleopPanel(QWidget):
    def __init__(self, core: ControlCore, parent=None):
        super().__init__(parent)
        self.core = core
        self.robot_id: int | None = None
        self.keys: set[int] = set()

        self.robot_label = QLabel("対象: なし（一覧かフィールドでロボットを選択）")
        self.robot_label.setStyleSheet("font-weight: bold;")
        self.enable = QCheckBox("キーボード操作を有効にする")
        self.enable.setChecked(True)
        self.v_max = QDoubleSpinBox()
        self.v_max.setRange(0.02, 0.6)
        self.v_max.setSingleStep(0.02)
        self.v_max.setValue(0.15)
        self.w_max = QDoubleSpinBox()
        self.w_max.setRange(0.2, 6.0)
        self.w_max.setSingleStep(0.2)
        self.w_max.setValue(1.5)
        drive = QGroupBox("走行")
        f = QFormLayout(drive)
        f.addRow(self.enable)
        f.addRow("並進 [m/s]", self.v_max)
        f.addRow("旋回 [rad/s]", self.w_max)
        f.addRow(QLabel(KEY_HELP))

        # LED
        self.led_color = QColor(0, 200, 255)
        self.color_btn = QPushButton("色を選ぶ")
        self.color_btn.clicked.connect(self._pick_color)
        self.pattern = QComboBox()
        self.pattern.addItems(list(m.LED_PATTERNS))
        led_send = QPushButton("LED 送信")
        led_send.clicked.connect(self._send_led)
        self.all_robots = QCheckBox("全台に送る")
        led = QGroupBox("LED / ブザー")
        g = QFormLayout(led)
        row = QHBoxLayout()
        row.addWidget(self.color_btn)
        row.addWidget(self.pattern)
        row.addWidget(led_send)
        g.addRow(row)
        self.melody = QComboBox()
        self.melody.addItems(list(m.MELODIES))
        play = QPushButton("♪ 鳴らす")
        play.clicked.connect(self._send_buzzer)
        row2 = QHBoxLayout()
        row2.addWidget(self.melody)
        row2.addWidget(play)
        g.addRow(row2)
        g.addRow(self.all_robots)

        # パラメータ
        params = QGroupBox("ロボットパラメータ (set_param)")
        h = QFormLayout(params)
        self.param_key = QComboBox()
        self.param_key.setEditable(True)
        self.param_key.addItems(["kp", "ki", "kff", "u_deadzone", "max_v", "max_w", "accel_limit", "wheel_radius",
                                 "tread", "watchdog_ms", "telemetry_hz", "batt_low_v"])
        self.param_value = QLineEdit("0.0")
        send_param = QPushButton("書き込み")
        send_param.clicked.connect(self._send_param)
        get_params = QPushButton("読み出し")
        get_params.clicked.connect(lambda: self._to_target(m.GetParams()))
        row3 = QHBoxLayout()
        row3.addWidget(self.param_key)
        row3.addWidget(self.param_value)
        row3.addWidget(send_param)
        row3.addWidget(get_params)
        h.addRow(row3)
        self.params_label = QLabel()
        self.params_label.setWordWrap(True)
        self.params_label.setStyleSheet("font-family: monospace; font-size: 10px;")
        h.addRow(self.params_label)

        # 制御権と ID 割当 (PROJECT_REVIEW F11/F12)
        own = QGroupBox("制御権・ロボット ID")
        o = QFormLayout(own)
        claim = QPushButton("このロボットの制御権を取る（他の操作PCから奪う）")
        claim.clicked.connect(lambda: self.robot_id is not None and self.core.fleet.force_claim(self.robot_id))
        o.addRow(claim)
        self.mac_combo = QComboBox()
        self.new_id = QSpinBox()
        self.new_id.setRange(0, 29)
        assign = QPushButton("ID を書き込む（再起動で反映）")
        assign.clicked.connect(self._assign_id)
        row4 = QHBoxLayout()
        row4.addWidget(self.mac_combo, 1)
        row4.addWidget(self.new_id)
        row4.addWidget(assign)
        o.addRow("MAC → 新しい ID", row4)
        self.id_note = QLabel()
        self.id_note.setWordWrap(True)
        o.addRow(self.id_note)

        lay = QVBoxLayout(self)
        lay.addWidget(self.robot_label)
        lay.addWidget(drive)
        lay.addWidget(led)
        lay.addWidget(params)
        lay.addWidget(own)
        lay.addStretch(1)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._drive)
        self.timer.start(50)

    def set_robot(self, rid: int) -> None:
        self.robot_id = rid
        self.robot_label.setText(f"対象: ロボット #{rid}")
        self.core.fleet.request_params(rid)

    def _targets(self) -> list[int | None]:
        return [None] if self.all_robots.isChecked() else ([self.robot_id] if self.robot_id is not None else [])

    def _to_target(self, msg: m.Message) -> None:
        for rid in self._targets():
            self.core.send_direct(rid, msg)

    def _pick_color(self) -> None:
        c = QColorDialog.getColor(self.led_color, self, "LED の色")
        if c.isValid():
            self.led_color = c
            self.color_btn.setStyleSheet(f"background-color: {c.name()};")

    def _send_led(self) -> None:
        c = self.led_color
        self._to_target(m.SetLed(r=c.red(), g=c.green(), b=c.blue(), pattern=self.pattern.currentText(),
                                 period_ms=800))

    def _send_buzzer(self) -> None:
        self._to_target(m.Buzzer(melody=self.melody.currentText()))

    def _send_param(self) -> None:
        try:
            value = float(self.param_value.text())
        except ValueError:
            return
        self._to_target(m.SetParam(key=self.param_key.currentText(), value=value))

    # ------------------------------------------------------------ キーボード
    def key_pressed(self, key: int) -> bool:
        K = Qt.Key
        if key == K.Key_Escape:
            self.core.estop_all()
            return True
        if key in (K.Key_W, K.Key_S, K.Key_A, K.Key_D, K.Key_Up, K.Key_Down, K.Key_Left, K.Key_Right, K.Key_Space):
            self.keys.add(key)
            return True
        return False

    def key_released(self, key: int) -> None:
        self.keys.discard(key)

    def release_all(self) -> None:
        """押されているキーをすべて離したことにして止める.

        ウィンドウのフォーカスが外れる（Alt+Tab・ダイアログ）と KeyRelease が届かず、キーが押されたままになって
        ロボットが走り続けるため、フォーカス喪失時に呼ぶ (PROJECT_REVIEW B4)。
        """
        if self.keys and self.robot_id is not None:
            self.core.set_manual(self.robot_id, 0.0, 0.0)
        self.keys.clear()

    def _assign_id(self) -> None:
        mac = self.mac_combo.currentData()
        if mac and self.core.fleet.assign_id(mac, self.new_id.value()):
            self.id_note.setText(f"{mac} に ID {self.new_id.value()} を書き込みました。ロボットを再起動してください")

    def _refresh_ids(self) -> None:
        fleet = self.core.fleet
        with fleet.lock:
            entries = sorted(fleet.hellos.items(), key=lambda kv: (kv[1][0], kv[0]))
        labels = [(f"{mac}（今 #{rid}）", mac) for mac, (rid, _a, _t) in entries]
        if [self.mac_combo.itemData(i) for i in range(self.mac_combo.count())] != [mac for _, mac in labels]:
            cur = self.mac_combo.currentData()
            self.mac_combo.clear()
            for text, mac in labels:
                self.mac_combo.addItem(text, mac)
            if cur:
                self.mac_combo.setCurrentIndex(max(0, self.mac_combo.findData(cur)))
        conflicts = fleet.id_conflicts()
        if conflicts:
            self.id_note.setText("⚠ ID 重複: " + "; ".join(f"#{rid}: {', '.join(macs)}" for rid, macs in conflicts.items()))

    def _drive(self) -> None:
        self._tick = getattr(self, "_tick", 0) + 1
        if self._tick % 20 == 0:
            self._refresh_ids()
        if self.robot_id is not None:
            p = self.core.fleet.get(self.robot_id)
            if p and p.params:
                self.params_label.setText("  ".join(f"{k}={v:g}" for k, v in sorted(p.params.items())))
        if not self.enable.isChecked() or self.robot_id is None or not self.keys:
            return
        K = Qt.Key
        k = self.keys
        if K.Key_Space in k:
            self.core.set_manual(self.robot_id, 0.0, 0.0)
            return
        fwd = (K.Key_W in k or K.Key_Up in k) - (K.Key_S in k or K.Key_Down in k)
        turn = (K.Key_A in k or K.Key_Left in k) - (K.Key_D in k or K.Key_Right in k)
        self.core.set_manual(self.robot_id, fwd * self.v_max.value(), turn * self.w_max.value())
