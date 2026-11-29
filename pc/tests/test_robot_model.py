import math

import pytest

from coco_link.common.geometry import Pose2D
from coco_link.protocol import messages as m
from coco_link.robot.firmware_model import ENC_COUNTS, EncoderUnwrapper, FirmwareModel, SensorInputs
from coco_link.robot.kinematics import body_to_wheel, integrate_unicycle, limit_wheel_speeds, wheel_to_body
from coco_link.robot.params import RobotParams
from coco_link.robot.plant import DiffDrivePlant

DT = 0.01


def test_kinematics_roundtrip():
    wl, wr = body_to_wheel(0.2, 1.5, 0.021, 0.09)
    assert wheel_to_body(wl, wr, 0.021, 0.09) == pytest.approx((0.2, 1.5))


def test_limit_preserves_ratio():
    wl, wr = limit_wheel_speeds(10.0, 30.0, 15.0)
    assert (wl, wr) == pytest.approx((5.0, 15.0))


def test_integrate_unicycle_full_circle():
    p = Pose2D()
    for _ in range(1000):
        p = integrate_unicycle(p, 0.2, 2 * math.pi / 10.0, 0.01)
    assert (p.x, p.y) == pytest.approx((0.0, 0.0), abs=1e-6)


def test_encoder_unwrap_across_zero():
    u = EncoderUnwrapper()
    seq = [4090, 4095, 3, 10, 4000, 10]
    counts = [u.update(r) for r in seq]
    assert counts == [0, 5, 9, 16, -90, 16]


def run(fw: FirmwareModel, plant: DiffDrivePlant, seconds: float, batt_v: float = 4.8):
    for _ in range(round(seconds / DT)):
        el, er = plant.encoder_raw()
        duty = fw.tick(DT, SensorInputs(enc_raw_l=el, enc_raw_r=er, batt_adc_v=batt_v / 2.0))
        plant.step(*duty, batt_v=batt_v, dt=DT)


def make(params: RobotParams | None = None):
    params = params or RobotParams()
    fw = FirmwareModel(1, {"wheel_radius": params.wheel_radius, "tread": params.tread})
    plant = DiffDrivePlant(params)
    run(fw, plant, 0.05)  # BOOT -> IDLE
    return fw, plant


def test_boot_to_idle():
    fw, _ = make()
    assert fw.state == m.STATE_IDLE


def test_cmd_vel_tracks_speed():
    fw, plant = make()
    for _ in range(100):  # 1 s 間 20Hz で指令し続ける
        fw.handle_message(m.CmdVel(vx=0.2, wz=0.0))
        run(fw, plant, 0.05)
    assert fw.state == m.STATE_RUNNING
    assert plant.vx == pytest.approx(0.2, abs=0.02)
    assert abs(plant.wz) < 0.1


def test_cmd_vel_tracks_rotation():
    fw, plant = make()
    for _ in range(40):
        fw.handle_message(m.CmdVel(vx=0.0, wz=2.0))
        run(fw, plant, 0.05)
    assert plant.wz == pytest.approx(2.0, abs=0.2)


def test_watchdog_stops_robot():
    fw, plant = make()
    for _ in range(20):
        fw.handle_message(m.CmdVel(vx=0.2, wz=0.0))
        run(fw, plant, 0.05)
    run(fw, plant, 0.35)   # 指令途絶 > 300 ms
    assert fw.state == m.STATE_IDLE
    run(fw, plant, 0.5)
    assert abs(plant.vx) < 0.01


def test_estop_latches():
    fw, plant = make()
    fw.handle_message(m.CmdVel(vx=0.2))
    run(fw, plant, 0.1)
    fw.handle_message(m.EStop())
    assert fw.tick(DT, SensorInputs(batt_adc_v=2.4)) == (0.0, 0.0)
    fw.handle_message(m.CmdVel(vx=0.2))
    assert fw.state == m.STATE_ESTOP
    fw.handle_message(m.ClearEStop())
    assert fw.state == m.STATE_IDLE


def test_cmd_wheel_is_open_loop():
    fw, plant = make()
    fw.handle_message(m.CmdWheel(left=0.5, right=-0.3))
    assert fw.tick(DT, SensorInputs(batt_adc_v=2.4)) == (0.5, -0.3)


def test_low_battery():
    fw, plant = make()
    run(fw, plant, 3.0, batt_v=4.0)
    assert fw.state == m.STATE_LOW_BATT
    fw.handle_message(m.CmdVel(vx=0.2))
    assert fw.state == m.STATE_LOW_BATT
    run(fw, plant, 3.0, batt_v=4.8)
    assert fw.state == m.STATE_IDLE


def test_set_param_clamps_and_replies():
    fw, _ = make()
    replies = fw.handle_message(m.SetParam(key="kp", value=5.0))
    assert isinstance(replies[0], m.Params)
    assert fw.params["kp"] == 1.0
    assert fw.handle_message(m.Ping(nonce=42)) == [m.Pong(nonce=42)]


def test_telemetry_encoder_matches_plant():
    fw, plant = make()
    for _ in range(20):
        fw.handle_message(m.CmdVel(vx=0.2))
        run(fw, plant, 0.05)
    t = fw.telemetry()
    # telemetry は直前の tick 時点の値なので、最後の 1 ステップ分だけ遅れる
    expected = plant.theta_l - plant.omega_l * DT
    assert t.enc.left_rad == pytest.approx(expected, abs=2 * 2 * math.pi / ENC_COUNTS)


def test_randomized_params_reproducible():
    import random
    a = RobotParams().randomized(random.Random(1))
    b = RobotParams().randomized(random.Random(1))
    assert a == b and a != RobotParams()


# ---------------------------------------------------------------- 異常系 (PROJECT_REVIEW B1/B3/B5)
def test_wheel_then_watchdog_does_not_jump():
    """cmd_vel → cmd_wheel(0,0) → 指令途絶 で、古い目標速度から急発進しない (B1)."""
    fw, plant = make()
    for _ in range(20):
        fw.handle_message(m.CmdVel(vx=0.3, wz=0.0))
        run(fw, plant, 0.05)
    for _ in range(10):
        fw.handle_message(m.CmdWheel(0.0, 0.0))
        run(fw, plant, 0.05)
    peak = 0.0
    for _ in range(80):     # 0.8 s: ウォッチドッグで IDLE へ
        run(fw, plant, DT)
        peak = max(peak, abs(fw.applied[0]), abs(fw.applied[1]))
    assert fw.state == m.STATE_IDLE
    assert peak < 0.2
    assert abs(plant.vx) < 0.02


def test_wheel_to_vel_starts_from_current_speed():
    fw, plant = make()
    for _ in range(10):
        fw.handle_message(m.CmdWheel(0.0, 0.0))
        run(fw, plant, 0.05)
    fw.handle_message(m.CmdVel(vx=0.0, wz=0.0))
    run(fw, plant, 0.2)
    assert max(abs(fw.applied[0]), abs(fw.applied[1])) < 0.05


def test_fault_cannot_be_escaped_by_estop():
    """FAULT から estop → clear_estop で IDLE に抜けられない (B3)."""
    fw = FirmwareModel(1)
    bad = SensorInputs(faults=["enc_l"], batt_adc_v=2.4)
    fw.tick(DT, bad)
    assert fw.state == m.STATE_FAULT
    fw.handle_message(m.EStop())
    fw.handle_message(m.ClearEStop())
    fw.tick(DT, bad)
    assert fw.state == m.STATE_FAULT
    fw.handle_message(m.CmdVel(vx=0.2))
    assert fw.state == m.STATE_FAULT


def test_runtime_fault_stops_robot():
    fw, plant = make()
    fw.handle_message(m.CmdVel(vx=0.2))
    run(fw, plant, 0.1)
    assert fw.state == m.STATE_RUNNING
    fw.tick(DT, SensorInputs(faults=["enc_r"], batt_adc_v=2.4))
    assert fw.state == m.STATE_FAULT
    assert fw.tick(DT, SensorInputs(faults=["enc_r"], batt_adc_v=2.4)) == (0.0, 0.0)


def test_encoder_stall_is_detected_and_cleared():
    """duty を出しているのに車輪が回らない → enc_stall → FAULT. clear_estop で解除."""
    fw = FirmwareModel(1)
    s = SensorInputs(batt_adc_v=2.4)      # エンコーダ値が変わらない（固着）
    fw.tick(DT, s)
    for _ in range(150):
        fw.handle_message(m.CmdWheel(0.8, 0.8))
        fw.tick(DT, s)
    assert fw.state == m.STATE_FAULT
    assert "enc_stall_l" in fw.telemetry().faults
    fw.handle_message(m.ClearEStop())
    assert fw.state == m.STATE_IDLE
    assert "enc_stall_l" not in fw.telemetry().faults


def test_non_finite_commands_are_ignored():
    """NaN/Inf を含む指令は捨てる。clamp も NaN を通さない (B5)."""
    fw, plant = make()
    rx = fw.rx_count
    fw.handle_message(m.CmdVel(vx=float("nan"), wz=0.0))
    fw.handle_message(m.CmdWheel(float("inf"), 0.0))
    assert fw.rx_count == rx and fw.state == m.STATE_IDLE
    fw.handle_message(m.CmdVel(vx=0.1, wz=0.0))
    run(fw, plant, 0.3)
    assert all(math.isfinite(d) for d in fw.applied)


# ---------------------------------------------------------------- 制御権 (PROJECT_REVIEW F12)
def test_claim_gates_commands_from_other_operators():
    fw, plant = make()
    a, b = ("10.0.0.1", 50000), ("10.0.0.2", 50000)
    fw.handle_message(m.Claim(session=11), a)
    assert fw.telemetry().owner == 11
    fw.handle_message(m.CmdVel(vx=0.2), b)                  # 制御権のない operator → 無視
    assert fw.state == m.STATE_IDLE
    fw.handle_message(m.Claim(session=22), b)               # 奪えない
    assert fw.owner_session == 11
    fw.handle_message(m.EStop(), b)                         # 非常停止は誰からでも
    assert fw.state == m.STATE_ESTOP
    fw.handle_message(m.ClearEStop(), b)                    # 解除は制御権を持つ側だけ
    assert fw.state == m.STATE_ESTOP
    fw.handle_message(m.ClearEStop(), a)
    fw.handle_message(m.CmdVel(vx=0.2), a)
    assert fw.state == m.STATE_RUNNING
    fw.handle_message(m.Claim(session=22, force=True), b)   # force なら奪える
    assert fw.owner_session == 22 and fw.owner_addr == b


def test_claim_expires_when_operator_goes_silent():
    fw, plant = make()
    fw.handle_message(m.Claim(session=11), ("a", 1))
    run(fw, plant, 3.2)
    fw.handle_message(m.Claim(session=22), ("b", 1))
    assert fw.owner_session == 22


def test_set_robot_id_is_pending_until_reboot():
    fw, _ = make()
    fw.handle_message(m.SetParam(key="robot_id", value=7))
    assert fw.robot_id == 1 and fw.pending_robot_id == 7
