"""ランチャー GUI.

各アプリは QProcess で **別プロセス** として起動する。各アプリは独自の QApplication・UDP ソケット・
スレッドを持つので、同一プロセスに載せると干渉するため。ランチャーは起動・停止とログ表示だけを行い、
アプリ間の通信には関与しない（実運用でコマンドを個別に打つのと同じ構成）。

- 実行するのは `sys.executable -m coco_link.apps.<app>`（venv の PATH 設定に依存しない。Mac/Windows 共通）
- 作業ディレクトリは project_root()（= pc/）に固定し、scenarios/・config/ の相対パスを解決させる
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path

from PySide6.QtCore import QProcess, QTimer
from PySide6.QtGui import QCloseEvent, QFont, QTextCursor
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from ...common.config import project_root

# アプリ名 → (表示名, モジュール, ログの接頭辞)
APPS: dict[str, tuple[str, str, str]] = {
    "operator": ("操作GUI", "coco_link.apps.operator", "op"),
    "sim": ("シミュレータ", "coco_link.apps.simulator", "sim"),
    "vision": ("ビジョン", "coco_link.apps.vision", "vis"),
}

NO_SCENARIO = "（なし）"
STOP_TIMEOUT_MS = 3000   # terminate 後、この時間で終わらなければ kill する


@dataclass
class LaunchOptions:
    """起動オプション（GUI の入力値）. コマンドライン引数に変換される."""

    scenario: Path | None = None   # sim: 初期配置 YAML
    robots: int = 0                # sim: ランダム追加台数
    headless: bool = False         # sim: GUI なし
    record: bool = False           # operator: 起動と同時に MCAP 記録
    camera: int | None = None      # vision: None なら合成映像
    extra: list[str] = field(default_factory=list)


def build_command(app: str, opts: LaunchOptions | None = None) -> list[str]:
    """起動するコマンド (argv) を組み立てる. 先頭は Python 実行ファイル."""
    opts = opts or LaunchOptions()
    # -u: 出力をバッファリングせず、ログ欄に即時表示する
    cmd = [sys.executable, "-u", "-m", APPS[app][1]]
    if app == "sim":
        if opts.scenario is not None:
            cmd += ["--scenario", str(opts.scenario)]
        if opts.robots > 0:
            cmd += ["--robots", str(opts.robots)]
        if opts.headless:
            cmd.append("--headless")
    elif app == "operator":
        if opts.record:
            cmd.append("--record")
    elif app == "vision":
        if opts.camera is not None:
            cmd += ["--camera", str(opts.camera)]
        else:
            cmd.append("--synthetic")
    return cmd + list(opts.extra)


def list_scenarios(root: Path | None = None) -> list[Path]:
    """scenarios/*.yaml を pc/ からの相対パスで返す."""
    root = root or project_root()
    return sorted(p.relative_to(root) for p in (root / "scenarios").glob("*.yaml"))


class AppRow:
    """1 アプリ分の起動・停止ボタンと状態表示、および子プロセス."""

    def __init__(self, app: str, log):
        self.app = app
        self.name, _, self.prefix = APPS[app]
        self._log = log
        self.proc: QProcess | None = None
        self.start_btn = QPushButton("起動")
        self.stop_btn = QPushButton("停止")
        self.status = QLabel("停止中")
        self.status.setMinimumWidth(110)
        self.stop_btn.clicked.connect(self.stop)
        self._update()

    def running(self) -> bool:
        return self.proc is not None and self.proc.state() != QProcess.ProcessState.NotRunning

    def start(self, opts: LaunchOptions) -> None:
        if self.running():
            return
        cmd = build_command(self.app, opts)
        proc = QProcess()
        proc.setWorkingDirectory(str(project_root()))
        proc.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        proc.readyReadStandardOutput.connect(lambda: self._read(proc))
        proc.finished.connect(lambda code, _status: self._finished(proc, code))
        proc.errorOccurred.connect(lambda err: self._error(proc, err))
        self.proc = proc
        self._log(f"[{self.prefix}] $ {' '.join(['python', *cmd[1:]])}")
        proc.start(cmd[0], cmd[1:])
        self._update()

    def stop(self) -> None:
        if not self.running():
            return
        proc = self.proc
        self._log(f"[{self.prefix}] 停止要求")
        proc.terminate()
        # Windows のコンソールアプリ（headless sim など）は terminate で終わらないので kill で止める
        QTimer.singleShot(STOP_TIMEOUT_MS, lambda: proc.state() != QProcess.ProcessState.NotRunning and proc.kill())

    def stop_blocking(self) -> None:
        """終了時用: 止まるまで待つ."""
        if not self.running():
            return
        self.proc.terminate()
        if not self.proc.waitForFinished(STOP_TIMEOUT_MS):
            self.proc.kill()
            self.proc.waitForFinished(1000)

    def _read(self, proc: QProcess) -> None:
        text = bytes(proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        for line in text.splitlines():
            self._log(f"[{self.prefix}] {line}")

    def _finished(self, proc: QProcess, code: int) -> None:
        if proc is not self.proc:
            return
        self._read(proc)
        self._log(f"[{self.prefix}] 終了 (code {code})")
        self.status.setText(f"終了 (code {code})")
        self._update(keep_status=True)

    def _error(self, proc: QProcess, err) -> None:
        if err == QProcess.ProcessError.FailedToStart:
            self._log(f"[{self.prefix}] 起動失敗: {proc.errorString()}")
            self.status.setText("起動失敗")
            self._update(keep_status=True)

    def _update(self, keep_status: bool = False) -> None:
        run = self.running()
        self.start_btn.setEnabled(not run)
        self.stop_btn.setEnabled(run)
        if run:
            self.status.setText("実行中")
        elif not keep_status:
            self.status.setText("停止中")


class LauncherWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("COCO-LINK ランチャー")
        self.resize(760, 560)

        self.log_view = QPlainTextEdit(readOnly=True)
        self.log_view.setMaximumBlockCount(5000)
        mono = QFont("Menlo" if sys.platform == "darwin" else "Consolas")
        mono.setStyleHint(QFont.StyleHint.Monospace)
        self.log_view.setFont(mono)

        self.rows = {app: AppRow(app, self.log) for app in APPS}

        # --- 各アプリのオプション ---
        self.scenario_combo = QComboBox()
        self.scenario_combo.addItem(NO_SCENARIO)
        for p in list_scenarios():
            self.scenario_combo.addItem(p.as_posix())
        idx = self.scenario_combo.findText("scenarios/demo_formation.yaml")
        if idx >= 0:
            self.scenario_combo.setCurrentIndex(idx)
        self.robots_spin = QSpinBox(minimum=0, maximum=20, prefix="+", suffix=" 台")
        self.robots_spin.setToolTip("シナリオに加えてランダム配置するロボット台数")
        self.headless_check = QCheckBox("GUI なし")
        self.record_check = QCheckBox("MCAP 記録")
        self.vision_source = QComboBox()
        self.vision_source.addItems(["合成映像", "カメラ"])
        self.camera_spin = QSpinBox(minimum=0, maximum=9, prefix="カメラ #")
        self.camera_spin.setEnabled(False)
        self.vision_source.currentIndexChanged.connect(lambda i: self.camera_spin.setEnabled(i == 1))

        option_widgets = {
            "operator": [self.record_check],
            "sim": [QLabel("シナリオ"), self.scenario_combo, self.robots_spin, self.headless_check],
            "vision": [self.vision_source, self.camera_spin],
        }

        grid = QGridLayout()
        for r, app in enumerate(["sim", "operator", "vision"]):
            row = self.rows[app]
            row.start_btn.clicked.connect(lambda _=False, a=app: self.start(a))
            label = QLabel(row.name)
            label.setStyleSheet("font-weight: bold")
            opts = QHBoxLayout()
            for w in option_widgets[app]:
                opts.addWidget(w)
            opts.addStretch(1)
            grid.addWidget(label, r, 0)
            grid.addWidget(row.start_btn, r, 1)
            grid.addWidget(row.stop_btn, r, 2)
            grid.addWidget(row.status, r, 3)
            grid.addLayout(opts, r, 4)
        grid.setColumnStretch(4, 1)
        apps_box = QGroupBox("アプリ")
        apps_box.setLayout(grid)

        demo_btn = QPushButton("シミュレータ＋操作GUI を起動")
        demo_btn.setToolTip("実機なしで動かすときの典型手順（シミュレータ → 操作GUI の順に起動）")
        demo_btn.clicked.connect(self.start_demo)
        stop_all_btn = QPushButton("すべて停止")
        stop_all_btn.clicked.connect(lambda: [row.stop() for row in self.rows.values()])
        clear_btn = QPushButton("ログ消去")
        clear_btn.clicked.connect(self.log_view.clear)
        buttons = QHBoxLayout()
        buttons.addWidget(demo_btn)
        buttons.addWidget(stop_all_btn)
        buttons.addStretch(1)
        buttons.addWidget(clear_btn)

        lay = QVBoxLayout()
        lay.addWidget(apps_box)
        lay.addLayout(buttons)
        lay.addWidget(QLabel(f"ログ（作業ディレクトリ: {project_root()}）"))
        lay.addWidget(self.log_view, 1)
        central = QWidget()
        central.setLayout(lay)
        self.setCentralWidget(central)

    def log(self, text: str) -> None:
        self.log_view.appendPlainText(text)
        self.log_view.moveCursor(QTextCursor.MoveOperation.End)

    def options(self) -> LaunchOptions:
        scen = self.scenario_combo.currentText()
        return LaunchOptions(
            scenario=None if scen == NO_SCENARIO else Path(scen),
            robots=self.robots_spin.value(),
            headless=self.headless_check.isChecked(),
            record=self.record_check.isChecked(),
            camera=self.camera_spin.value() if self.vision_source.currentIndex() == 1 else None,
        )

    def start(self, app: str) -> None:
        self.rows[app].start(self.options())

    def start_demo(self) -> None:
        self.start("sim")
        self.start("operator")

    def running_apps(self) -> list[str]:
        return [row.name for row in self.rows.values() if row.running()]

    def stop_all(self) -> None:
        for row in self.rows.values():
            row.stop_blocking()

    def closeEvent(self, event: QCloseEvent) -> None:
        running = self.running_apps()
        if running:
            ans = QMessageBox.question(
                self, "終了確認", f"実行中のアプリ（{'・'.join(running)}）も停止して終了しますか？")
            if ans != QMessageBox.StandardButton.Yes:
                event.ignore()
                return
        self.stop_all()
        event.accept()
