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


def run_stuck_encoder(fw: FirmwareModel, seconds: float, vx: float, wz: float, faults=()):
    """エンコーダが固着（raw が一定）したまま cmd_vel を送り続ける. 最後の duty を返す."""
    duty = (0.0, 0.0)
    for k in range(round(seconds / DT)):
        if k % 5 == 0:
            fw.handle_message(m.CmdVel(vx=vx, wz=wz))
        duty = fw.tick(DT, SensorInputs(enc_raw_l=1000, enc_raw_r=1000, batt_adc_v=2.4, faults=list(faults)))
    return duty


def test_open_loop_uses_feedforward_only():
    fw, _ = make()
    fw.set_param("wheel_fb", 0)
    duty = run_stuck_encoder(fw, 2.0, vx=0.1, wz=0.0)
    w = 0.1 / fw.params["wheel_radius"]
    expected = fw.params["kff"] * w + fw.params["u_deadzone"]
    assert duty == pytest.approx((expected, expected), abs=1e-3)
    assert not any(f.endswith("_stall") for f in fw.faults)


def test_stuck_encoder_detected_and_falls_back_to_open_loop():
    fw, _ = make()
    run_stuck_encoder(fw, 0.3, vx=0.1, wz=0.0)
    assert fw.feedback_enabled()                      # 0.5 s 未満ではまだ判定しない
    duty = run_stuck_encoder(fw, 2.0, vx=0.1, wz=0.0)
    assert "enc_l_stall" in fw.faults and "enc_r_stall" in fw.faults
    assert fw.state == m.STATE_RUNNING                # 走行は止めない
    assert not fw.feedback_enabled()
    assert max(abs(d) for d in duty) < 0.5            # PI の積分で ±1 に張り付かない


def test_stall_clears_when_wheel_turns():
    fw, plant = make()
    run_stuck_encoder(fw, 1.5, vx=0.1, wz=0.0)
    assert not fw.feedback_enabled()
    for _ in range(20):
        fw.handle_message(m.CmdVel(vx=0.2, wz=0.0))
        run(fw, plant, 0.05)
    assert fw.feedback_enabled()
    assert not any(f.endswith("_stall") for f in fw.faults)


def test_encoder_fault_blocks_only_with_feedback():
    fw = FirmwareModel(1)
    fw.tick(DT, SensorInputs(faults=["enc_l"]))
    assert fw.state == m.STATE_FAULT
    fw = FirmwareModel(1, {"wheel_fb": 0})
    fw.tick(DT, SensorInputs(faults=["enc_l"]))
    assert fw.state == m.STATE_IDLE


def test_stale_commands_are_dropped():
    """まとめて届いた・順序が入れ替わった古い走行指令は捨てる (spec §7)."""
    fw, plant = make()
    run(fw, plant, 0.05)
    op = ("192.168.0.10", 50000)
    fw.handle_message(m.CmdVel(vx=0.2), seq=10, src=op)
    fw.handle_message(m.CmdVel(vx=0.05), seq=9, src=op)       # 遅れて届いた古い指令
    assert fw._cmd_vx == 0.2 and fw.stale_count == 1
    fw.handle_message(m.CmdVel(vx=0.1), seq=10, src=op)       # 重複も捨てる
    assert fw._cmd_vx == 0.2
    fw.handle_message(m.Stop(), seq=11, src=op)
    fw.handle_message(m.CmdVel(vx=0.2), seq=10, src=op)       # 停止より古い走行指令で動き出さない
    assert fw.state == m.STATE_IDLE
    # 非走行メッセージは seq に関係なく処理する
    assert fw.handle_message(m.Ping(nonce=1), seq=1, src=op) == [m.Pong(nonce=1)]


def test_stale_check_resets_on_new_source_and_seq_wrap():
    fw, plant = make()
    run(fw, plant, 0.05)
    op = ("192.168.0.10", 50000)
    fw.handle_message(m.CmdVel(vx=0.2), seq=0xFFFFFFFF, src=op)
    fw.handle_message(m.CmdVel(vx=0.1), seq=0, src=op)        # uint32 の巻き戻りは新しい
    assert fw._cmd_vx == 0.1
    fw.handle_message(m.CmdVel(vx=0.15), seq=0, src=("192.168.0.10", 50001))  # operator 再起動（ポートが変わる）
    assert fw._cmd_vx == 0.15
    run(fw, plant, 0.5)                                        # ウォッチドッグ時間以上空いた
    fw.handle_message(m.CmdVel(vx=0.05), seq=0, src=("192.168.0.10", 50001))
    assert fw._cmd_vx == 0.05


# ---------------------------------------------------------------- 指令切替時の急発進防止 (spec §5.3)
def test_wheel_then_watchdog_does_not_jump():
    """cmd_vel → cmd_wheel(0,0) → 指令途絶 で、古い目標速度から急発進しない."""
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
    for _ in range(20):
        fw.handle_message(m.CmdVel(vx=0.3, wz=0.0))
        run(fw, plant, 0.05)
    for _ in range(10):
        fw.handle_message(m.CmdWheel(0.0, 0.0))
        run(fw, plant, 0.05)
    fw.handle_message(m.CmdVel(vx=0.0, wz=0.0))
    run(fw, plant, 0.2)
    assert max(abs(fw.applied[0]), abs(fw.applied[1])) < 0.05


def _feed_raw(fw: FirmwareModel, raws):
    for raw in raws:
        fw.tick(DT, SensorInputs(enc_raw_l=raw, enc_raw_r=raw, batt_adc_v=2.4))


def test_encoder_clip_holds_omega():
    """換算範囲の端に張り付いている間は角速度を保持し、長く続いたら 0 へ落とす (spec §5.1)."""
    fw, _ = make()
    step = 40                                   # 40 count / 10 ms ≒ 6.1 rad/s
    _feed_raw(fw, [(2000 + step * k) % ENC_COUNTS for k in range(52)])   # 4040 まで定速
    w = fw._omega[0]
    assert w == pytest.approx(step * 2 * math.pi / ENC_COUNTS / DT, rel=0.05)
    _feed_raw(fw, [ENC_COUNTS - 1] * 10)        # 100 ms 張り付き
    assert fw._omega[0] == pytest.approx(w, rel=0.15)   # 張り付く直前の 1 周期分の差だけ
    _feed_raw(fw, [ENC_COUNTS - 1] * 40)        # 合計 500 ms: 保持をやめて減衰
    assert abs(fw._omega[0]) < 0.2 * w
