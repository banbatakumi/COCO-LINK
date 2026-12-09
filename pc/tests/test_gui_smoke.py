"""GUI のスモークテスト（ヘッドレスで起動して落ちないこと）."""

import pytest

pytest.importorskip("PySide6.QtWidgets")

from PySide6.QtWidgets import QApplication  # noqa: E402

from coco_link.common.config import NetworkConfig  # noqa: E402
from coco_link.common.geometry import Pose2D  # noqa: E402
from coco_link.fleet.control_core import ControlCore  # noqa: E402
from coco_link.sim.engine import SimConfig, SimEngine  # noqa: E402
from coco_link.sim.runner import SimRunner  # noqa: E402


@pytest.fixture(scope="module")
def qapp():
    return QApplication.instance() or QApplication([])


def test_simulator_window(qapp):
    from coco_link.apps.simulator.main_window import SimulatorWindow
    e = SimEngine(SimConfig())
    e.add_robot(1, Pose2D(1, 1, 0))
    e.add_body("person", 2, 1)
    runner = SimRunner(e, network=False).start()
    w = SimulatorWindow(e, runner)
    w.show()
    for _ in range(10):
        w._refresh()
        qapp.processEvents()
    assert not w.grab().isNull()
    w.close()


def test_operator_window(qapp):
    from coco_link.apps.operator.__main__ import build_window
    core = ControlCore(NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0))
    core.start(thread=False)
    try:
        w = build_window(core)
        w.show()
        for name in core.modes:
            w.mode_panel.combo.setCurrentText(name)    # 全モードのフォームが生成できる
            assert w.mode_panel.form is not None
            w.mode_panel.form.values()
        core.tick()
        w._refresh()
        qapp.processEvents()
        assert not w.grab().isNull()
        w.close()
    finally:
        core.close()


def test_vision_window(qapp):
    import time

    from coco_link.apps.vision.main_window import VisionWindow
    from coco_link.common.config import FieldConfig
    from coco_link.vision.pipeline import VisionPipeline
    from coco_link.vision.sources import SyntheticSource
    from coco_link.vision.worker import VisionWorker

    worker = VisionWorker(SyntheticSource(), VisionPipeline(FieldConfig.load(), marker_height=0.0), None).start()
    w = VisionWindow(worker)
    w.show()
    deadline = time.monotonic() + 5
    while worker.latest()[1] is None and time.monotonic() < deadline:
        time.sleep(0.05)
    w._refresh()
    w.show_mask.setChecked(True)
    w._refresh()
    qapp.processEvents()
    assert worker.latest()[1].calibrated
    w.close()


def test_launcher_build_command():
    import sys
    from pathlib import Path

    from coco_link.apps.launcher.main_window import LaunchOptions, build_command

    py = [sys.executable, "-u", "-m"]
    assert build_command("operator") == [*py, "coco_link.apps.operator"]
    assert build_command("operator", LaunchOptions(record=True))[-1] == "--record"
    scen = Path("scenarios/demo_formation.yaml")
    assert build_command("sim", LaunchOptions(scenario=scen, robots=2, headless=True)) == [
        *py, "coco_link.apps.simulator", "--scenario", str(scen), "--robots", "2", "--headless"]
    assert build_command("vision")[-1] == "--synthetic"
    assert build_command("vision", LaunchOptions(camera=1))[-2:] == ["--camera", "1"]


def test_launcher_window(qapp):
    from coco_link.apps.launcher.main_window import LauncherWindow

    w = LauncherWindow()
    w.show()
    items = [w.scenario_combo.itemText(i) for i in range(w.scenario_combo.count())]
    assert "scenarios/demo_formation.yaml" in items
    assert w.options().scenario is not None
    assert not w.grab().isNull()
    assert w.running_apps() == []
    w.close()


def test_launcher_runs_child_process(qapp):
    """ヘッドレス sim を実際に子プロセス起動し、終了とログ取得を確認する."""
    import time

    from coco_link.apps.launcher.main_window import LauncherWindow, LaunchOptions

    w = LauncherWindow()
    row = w.rows["sim"]
    row.start(LaunchOptions(headless=True, robots=1, extra=["--quit-after", "0.5"]))
    deadline = time.monotonic() + 30
    while row.running() and time.monotonic() < deadline:
        qapp.processEvents()
        time.sleep(0.02)
    qapp.processEvents()
    assert not row.running()
    assert row.proc.exitCode() == 0
    assert "running headless" in w.log_view.toPlainText()
    w.close()
