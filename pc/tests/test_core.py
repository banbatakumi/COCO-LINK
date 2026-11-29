"""ControlCore / WorldModel / RobotProxy の単体テスト（PROJECT_REVIEW B7/B8/B9/L2/L4/L5/L6/O5）."""

import threading
import time

import pytest

from coco_link.common.config import NetworkConfig
from coco_link.common.geometry import Pose2D
from coco_link.fleet.control_core import ControlCore
from coco_link.fleet.robot_proxy import LinkStats, OdomSample, RobotProxy
from coco_link.modes.base import Mode
from coco_link.protocol import messages as m
from coco_link.robot.kinematics import integrate_unicycle, integrate_wheel_odometry


def net(**kw):
    return NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0, **kw)


class FakeClock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def add_robot(core, rid, pose=(1.0, 1.0, 0.0), state="IDLE"):
    proxy = RobotProxy(rid, ("127.0.0.1", 9), last_rx=core.clock())
    proxy.telemetry = m.Telemetry(robot_id=rid, state=state)
    core.fleet.robots[rid] = proxy
    core.world_model.inject(m.WorldState(field=m.FieldSize(3, 2), robots=[m.DetectedRobot(rid, *pose)]),
                            now=core.clock())
    return proxy


# ---------------------------------------------------------------- オドメトリ (O5)
def samples_const(v_l, v_r, r=0.02, t0=0.0, t1=1.0, hz=100):
    n = int((t1 - t0) * hz) + 1
    return [OdomSample(t0 + i / hz, v_l / r * i / hz, v_r / r * i / hz, v_l / r, v_r / r) for i in range(n)]


def test_wheel_odometry_matches_unicycle_at_constant_speed():
    r, b = 0.02, 0.09
    s = samples_const(0.1, 0.15, r)
    p = integrate_wheel_odometry(Pose2D(1, 1, 0.3), 0.2, 0.8, s, r, b)
    vx, wz = 0.125, 0.05 / b
    q = integrate_unicycle(Pose2D(1, 1, 0.3), vx, wz, 0.6)
    assert p.distance_to(q) < 1e-6 and p.th == pytest.approx(q.th, abs=1e-6)


def test_wheel_odometry_uses_actual_acceleration():
    """加速中は「最新速度一定」の外挿より正確."""
    r, b = 0.02, 0.09
    s = [OdomSample(i / 100, 0.5 * (i / 100) ** 2 / r, 0.5 * (i / 100) ** 2 / r, (i / 100) / r, (i / 100) / r)
         for i in range(101)]          # 1 m/s² で加速
    p = integrate_wheel_odometry(Pose2D(), 0.0, 1.0, s, r, b)
    assert p.x == pytest.approx(0.5, abs=1e-3)       # 真値 0.5 m（一定速度の外挿だと 1.0 m）
    ahead = integrate_wheel_odometry(Pose2D(), 0.0, 1.1, s, r, b)
    assert ahead.x == pytest.approx(0.5 + 0.1, abs=2e-3)   # 最終サンプルより先は最終速度で外挿


# ---------------------------------------------------------------- 時刻同期 (L4) と通信統計 (F4)
def test_clock_offset_prefers_min_rtt():
    p = RobotProxy(1, ("x", 1))
    p.add_clock_sample(10.0, 10.2, 1000.15)      # RTT 200 ms（非対称）
    p.add_clock_sample(20.0, 20.004, 1010.002)   # RTT 4 ms
    assert p.clock_offset == pytest.approx(990.0, abs=1e-6)
    assert p.robot_to_local(1015.0, fallback=0.0) == pytest.approx(25.0)


def test_link_stats_counts_loss_and_reorder():
    ls = LinkStats()
    for seq in (1, 2, 3, 6, 5, 7):
        ls.on_seq(seq)
    assert ls.lost == 2 and ls.reordered == 1
    assert 0 < ls.loss_rate < 0.5


def test_world_model_integrates_odometry_samples():
    clock = FakeClock(100.0)
    core = ControlCore(net(sync_to_vision=False), clock=clock)
    try:
        proxy = add_robot(core, 1)
        proxy.odom.extend(samples_const(0.2, 0.2, core.world_model.robot_params(1).wheel_radius, 99.9, 100.0))
        core.world_model.latest.latency_ms = 50.0
        st = core.world_model.snapshot().robots[1]
        assert st.pose.x == pytest.approx(1.0 + 0.2 * 0.05, abs=1e-4)
    finally:
        core.close()


# ---------------------------------------------------------------- ControlCore
class BoomMode(Mode):
    name = "boom"

    def step(self, world, dt):
        raise RuntimeError("bug")


class VizMode(Mode):
    name = "viz"

    def step(self, world, dt):
        self.viz.targets.clear()
        for i in range(50):
            self.viz.targets[i] = Pose2D()
        return {}


def test_mode_exception_stops_mode_but_keeps_manual():
    clock = FakeClock()
    core = ControlCore(net(sync_to_vision=False), clock=clock)
    try:
        add_robot(core, 1)
        core.modes["boom"] = BoomMode
        core.start_mode("boom")
        core.set_manual(1, 0.1, 0.0)
        snap = core.tick()
        assert core.mode is None and "異常終了" in snap.mode_error
        assert snap.commands[1].vx == pytest.approx(0.1)
    finally:
        core.close()


def test_snapshot_viz_is_a_copy():
    core = ControlCore(net(sync_to_vision=False), clock=FakeClock())
    try:
        core.modes["viz"] = VizMode
        core.start_mode("viz")
        snap = core.tick()
        assert snap.viz is not core.mode.viz and len(snap.viz.targets) == 50
    finally:
        core.close()


def test_estop_burst_abort_and_pending():
    clock = FakeClock()
    core = ControlCore(net(sync_to_vision=False), clock=clock)
    sent = []
    core.fleet.listeners.append(lambda d, rid, msg, now, t: sent.append(msg.TYPE) if d == "tx" else None)
    aborted = []

    class Override:
        active = True

        def step(self, world, dt):
            return {}

        def abort(self, reason):
            aborted.append(reason)
    try:
        add_robot(core, 1, state="RUNNING")
        core.set_override(Override())
        core.estop_all()
        assert sent.count("estop") == 3 and aborted == ["E-STOP"]
        assert core.tick().estop_pending == [1]          # まだ ESTOP を報告していない
        core.fleet.robots[1].telemetry = m.Telemetry(robot_id=1, state="ESTOP")
        assert core.tick().estop_pending == []
    finally:
        core.close()


def test_loop_syncs_to_vision_and_reports_timing():
    core = ControlCore(net(control_hz=5.0, sync_to_vision=True))
    ticks = []
    core.tick_listeners.append(lambda s: ticks.append(time.monotonic()))
    core.start()
    try:
        time.sleep(0.25)
        n0 = len(ticks)
        t_sent = time.monotonic()
        core.world_model._on_message(type("E", (), {"msg": m.WorldState()})(), ("x", 0))
        deadline = time.monotonic() + 0.5
        while len(ticks) == n0 and time.monotonic() < deadline:
            time.sleep(0.001)
        assert len(ticks) > n0 and ticks[n0] - t_sent < 0.1      # 5 Hz（200 ms）の周期を待たずにすぐ回る
        assert core.snapshot.timing.period_max_ms > 0
    finally:
        core.close()


def test_snapshot_is_thread_safe():
    core = ControlCore(net(sync_to_vision=False), clock=FakeClock())
    errors = []
    try:
        for rid in range(1, 10):
            add_robot(core, rid, pose=(rid * 0.2, 1.0, 0.0))

        def worker():
            try:
                for _ in range(200):
                    core.world_model.snapshot()
            except Exception as e:    # pragma: no cover
                errors.append(e)
        ts = [threading.Thread(target=worker) for _ in range(4)]
        for t in ts:
            t.start()
        for t in ts:
            t.join()
        assert not errors
    finally:
        core.close()



def test_battery_manager_retires_low_robot_and_mode_regroups():
    clock = FakeClock(100.0)
    core = ControlCore(net(sync_to_vision=False), clock=clock)
    try:
        for rid, x in ((1, 1.0), (2, 1.5), (3, 2.0)):
            p = add_robot(core, rid, pose=(x, 1.0, 0.0))
            p.telemetry = m.Telemetry(robot_id=rid, state="IDLE", batt_v=5.0)
        core.world_model.inject(m.WorldState(field=m.FieldSize(3, 2), robots=[
            m.DetectedRobot(1, 1.0, 1.0, 0.0), m.DetectedRobot(2, 1.5, 1.0, 0.0), m.DetectedRobot(3, 2.0, 1.0, 0.0)]),
            now=clock.t)
        core.start_mode("フォーメーション")
        core.fleet.robots[2].telemetry = m.Telemetry(robot_id=2, state="IDLE", batt_v=4.3)
        for _ in range(3):
            for rid in (1, 2, 3):
                core.fleet.robots[rid].last_rx = clock.t
            core.world_model.latest_rx = clock.t
            snap = core.tick()
            clock.t += 3.0
        assert 2 in core.battery.retiring and snap.world.robots[2].retiring
        assert set(core.mode.assignment) == {1, 3}        # 残り 2 台で隊形を組み直した
        assert snap.commands[2].led == (255, 120, 0, "breath")
        core.fleet.robots[2].telemetry = m.Telemetry(robot_id=2, state="IDLE", batt_v=5.0)   # 電池交換
        core.tick()
        assert 2 not in core.battery.retiring
    finally:
        core.close()
