"""operator 側（FleetManager / WorldModel / ControlCore）とシミュレータを UDP で繋いだ結合テスト."""

import random
import time

import pytest

from coco_link.common.config import NetworkConfig
from coco_link.common.geometry import Pose2D
from coco_link.fleet.control_core import ControlCore
from coco_link.fleet.fleet_manager import FleetManager
from coco_link.fleet.world_model import WorldModel
from coco_link.protocol import messages as m
from coco_link.sim.engine import SimConfig, SimEngine
from coco_link.sim.runner import SimRunner


def wait_until(cond, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def system():
    """operator(ランダムポート) + シミュレータ(実時間) を起動."""
    op_net = NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0, control_hz=20)
    core = ControlCore(op_net)
    core.start()
    sim_net = NetworkConfig(operator_host="127.0.0.1", bind_host="127.0.0.1",
                            operator_robot_port=core.fleet.endpoint.port,
                            operator_vision_port=core.world_model.endpoint.port,
                            robot_port=random.randint(40000, 45000))
    engine = SimEngine(SimConfig(seed=5, param_spread=0.05))
    engine.add_robot(1, Pose2D(1.0, 1.0, 0.0))
    engine.add_robot(2, Pose2D(2.0, 1.0, 3.14))
    engine.add_body("person", 1.5, 1.6)
    runner = SimRunner(engine, sim_net).start()
    yield core, engine
    runner.stop()
    core.close()


def test_discovery_telemetry_and_vision(system):
    core, engine = system
    assert wait_until(lambda: core.fleet.connected_ids() == [1, 2])
    assert wait_until(lambda: all(p.telemetry is not None for p in core.fleet.robots.values()))
    assert wait_until(lambda: all(p.sim_truth is not None for p in core.fleet.robots.values()), 3.0)
    world = core.world_model.snapshot()
    assert world.robots[1].pose is not None
    assert world.robots[1].pose.distance_to(engine.robots[1].pose) < 0.05
    assert len(world.persons) == 1
    assert wait_until(lambda: core.fleet.get(1).rtt_ms is not None)


def test_manual_drive_and_estop(system):
    core, engine = system
    assert wait_until(lambda: core.fleet.connected_ids() == [1, 2])
    x0 = engine.robots[1].pose.x
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.0:
        core.set_manual(1, 0.2, 0.0)
        time.sleep(0.05)
    assert engine.robots[1].pose.x > x0 + 0.1
    core.estop_all()
    assert wait_until(lambda: engine.robots[1].firmware.state == m.STATE_ESTOP)
    core.clear_estop_all()
    assert wait_until(lambda: engine.robots[1].firmware.state == m.STATE_IDLE)


def test_formation_over_udp(system):
    core, engine = system
    assert wait_until(lambda: len(core.world_model.snapshot().usable_robots()) == 2)
    mode_cls = core.modes["フォーメーション"]
    core.start_mode("フォーメーション", mode_cls.Params(shape="line", spacing=0.4, center_x=1.5, center_y=0.8))
    assert wait_until(lambda: "完成" in core.snapshot.mode_status, timeout=20.0), core.snapshot.mode_status
    core.stop_mode()


def test_world_model_extrapolates_latency():
    """ビジョン遅延をエンコーダ速度で補償する."""
    t = [100.0]
    net = NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0)
    fleet = FleetManager(net, clock=lambda: t[0])
    wm = WorldModel(net, fleet, clock=lambda: t[0])
    try:
        ws = m.WorldState(latency_ms=100.0, field=m.FieldSize(3, 2), robots=[m.DetectedRobot(1, 1.0, 1.0, 0.0)])
        wm.inject(ws, now=100.0)
        from coco_link.fleet.robot_proxy import RobotProxy
        proxy = RobotProxy(1, ("127.0.0.1", 1), last_rx=100.0)
        r = wm.robot_params(1).wheel_radius
        proxy.telemetry = m.Telemetry(robot_id=1, state="RUNNING", enc=m.Encoders(wl=0.2 / r, wr=0.2 / r))
        fleet.robots[1] = proxy
        st = wm.snapshot().robots[1]
        assert st.pose.x == pytest.approx(1.0 + 0.2 * 0.1, abs=1e-6)
        assert st.pose_source == "vision"
        t[0] = 100.3      # ビジョンが途絶 → 推測航法
        st = wm.snapshot().robots[1]
        assert st.pose_source == "odom" and st.pose.x == pytest.approx(1.0 + 0.2 * 0.4, abs=1e-6)
        t[0] = 101.0      # 長く途絶 → 不明
        assert wm.snapshot().robots[1].pose is None
    finally:
        fleet.close()
        wm.close()


def test_mcap_logging_during_run(system, tmp_path):
    from coco_link.datalog import McapLogger, read_mcap
    core, engine = system
    log = McapLogger(core)
    log.start(tmp_path / "run.mcap")
    assert wait_until(lambda: core.fleet.connected_ids() == [1, 2])
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.6:
        core.set_manual(1, 0.1, 0.0)
        time.sleep(0.05)
    core.estop_all()
    time.sleep(0.2)
    path = log.stop()
    topics = {t for t, _, _ in read_mcap(path)}
    assert {"/robot/1/telemetry", "/robot/1/cmd/cmd_vel", "/vision/world_state", "/core/state", "/core/event"} <= topics


def test_fleet_drops_message_with_mismatched_robot_id():
    from coco_link.protocol import Envelope
    net = NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0)
    fleet = FleetManager(net)
    try:
        fleet._on_message(Envelope(m.Telemetry(robot_id=0), "robot:3", 0, 0), ("127.0.0.1", 1))
        assert fleet.robots == {}
        fleet._on_message(Envelope(m.Telemetry(robot_id=3), "robot:3", 0, 0), ("127.0.0.1", 1))
        assert list(fleet.robots) == [3]
    finally:
        fleet.close()


def test_second_operator_cannot_drive_and_id_conflicts_are_detected(system):
    """2 台目の operator は制御権がなく走らせられない。force で奪える (F12). ID 重複を検出 (F11)."""
    core, engine = system
    assert wait_until(lambda: core.fleet.connected_ids() == [1, 2])
    assert wait_until(lambda: engine.robots[1].firmware.owner_session == core.fleet.session)
    other = FleetManager(NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0))
    other.start()
    try:
        addr = core.fleet.get(1).addr
        other.robots[1] = __import__("coco_link.fleet.robot_proxy", fromlist=["x"]).RobotProxy(1, addr, last_rx=1e12)
        x0 = engine.robots[1].pose.x
        for _ in range(10):
            other.send(1, m.CmdVel(vx=0.3))
            time.sleep(0.05)
        assert abs(engine.robots[1].pose.x - x0) < 0.01           # 無視された
        assert wait_until(lambda: not core.fleet.owned_by_other(1))
        other.force_claim(1)
        assert wait_until(lambda: core.fleet.owned_by_other(1), 2.0)
    finally:
        other.close()
    # 同じ ID を別の MAC が名乗る
    core.fleet.hellos["02:00:00:00:00:99"] = (1, ("127.0.0.1", 1), core.fleet.clock())
    assert wait_until(lambda: 1 in core.fleet.id_conflicts(), 2.0)
    mac = engine.robots[2].firmware.mac
    assert wait_until(lambda: mac in core.fleet.hellos, 2.0)
    assert core.fleet.assign_id(mac, 9)
    assert wait_until(lambda: engine.robots[2].firmware.pending_robot_id == 9, 2.0)
