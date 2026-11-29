import json
import time

import pytest

from coco_link.net import UdpEndpoint
from coco_link.protocol import (
    MAX_DATAGRAM,
    MESSAGE_TYPES,
    Buzzer,
    CmdVel,
    DetectedObject,
    DetectedRobot,
    FieldSize,
    Hello,
    Imu,
    ProtocolError,
    Sender,
    SetLed,
    Telemetry,
    WorldState,
    decode,
    encode,
)


@pytest.mark.parametrize("cls", list(MESSAGE_TYPES.values()))
def test_roundtrip_defaults(cls):
    msg = cls()
    env = decode(encode(msg, "op", 7, 1234))
    assert env.msg == msg
    assert (env.src, env.seq, env.t_ms) == ("op", 7, 1234)


def test_roundtrip_nested():
    t = Telemetry(robot_id=4, state="RUNNING", faults=["imu"], batt_v=4.81, us_front_m=0.42,
                  imu=Imu(az=9.8, gz=-0.25))
    env = decode(encode(t, "robot:4"))
    assert env.msg == t
    assert env.robot_id == 4


def test_wire_format_matches_spec():
    """docs/protocol.md §3 の例と同じ形になること."""
    raw = encode(CmdVel(vx=0.15, wz=-0.3), "op", 1024, 53122)
    assert json.loads(raw) == {"v": 1, "type": "cmd_vel", "src": "op", "seq": 1024, "t_ms": 53122,
                               "vx": 0.15, "wz": -0.3}


def test_optional_melody_is_omitted():
    assert "melody" not in json.loads(encode(Buzzer(freq_hz=440, dur_ms=100), "op"))
    assert decode(encode(Buzzer(melody="ok"), "op")).msg.melody == "ok"


def test_unknown_keys_are_ignored():
    raw = b'{"v":1,"type":"cmd_vel","src":"op","seq":0,"t_ms":0,"vx":0.1,"wz":0,"future":1}'
    assert decode(raw).msg == CmdVel(0.1, 0.0)


@pytest.mark.parametrize("raw", [b"not json", b"[]", b'{"v":2,"type":"stop"}', b'{"v":1,"type":"nope"}',
                                 b'{"v":1,"type":"cmd_vel","vx":"fast"}'])
def test_invalid_rejected(raw):
    with pytest.raises(ProtocolError):
        decode(raw)


def test_size_limits():
    """典型的な最大構成（ロボット30台・物体各10個）が 1400 byte に収まること."""
    ws = WorldState(frame=123456, stamp_ms=99999, latency_ms=33.3, field=FieldSize(3.0, 2.0),
                    robots=[DetectedRobot(i, 1.234567, 1.234567, -3.141592, 0.99) for i in range(12)],
                    persons=[DetectedObject(1.2345, 1.2345, 0.15)] * 4,
                    obstacles=[DetectedObject(1.2345, 1.2345, 0.15)] * 4,
                    cargo=[DetectedObject(1.2345, 1.2345, 0.15)] * 4)
    assert len(encode(ws, "vision")) <= MAX_DATAGRAM
    t = Telemetry(robot_id=29, state="LOW_BATT", faults=["imu", "enc_l", "enc_r", "us_front"],
                  batt_v=4.123456, us_front_m=1.234567, us_rear_m=1.234567,
                  imu=Imu(*[-12.345678] * 6), rssi=-70, loop_dt_us=10000, rx_count=4000000000)
    assert len(encode(t, "robot:29")) < 600


def test_sender_increments_seq():
    s = Sender("op")
    seqs = [decode(s.encode(SetLed())).seq for _ in range(3)]
    assert seqs == [0, 1, 2]


def test_udp_loopback():
    received = []
    rx = UdpEndpoint("op", "127.0.0.1", 0, on_message=lambda env, addr: received.append((env, addr))).start()
    tx = UdpEndpoint("robot:1", "127.0.0.1", 0)
    try:
        tx.send(Hello(robot_id=1, fw="test"), ("127.0.0.1", rx.port))
        deadline = time.monotonic() + 2.0
        while not received and time.monotonic() < deadline:
            time.sleep(0.01)
        assert received
        env, addr = received[0]
        assert env.msg == Hello(robot_id=1, fw="test")
        assert addr[1] == tx.port
    finally:
        rx.close()
        tx.close()


# ---------------------------------------------------------------- 異常系 (PROJECT_REVIEW B2/B5/B6)
BAD_PACKETS = [
    b'{"v":1,"type":"ping","src":"op","seq":"abc","t_ms":0,"nonce":1}',     # seq が文字列
    b'{"v":1,"type":["x"],"src":"op","seq":0,"t_ms":0}',                    # type が配列
    b'{"v":1,"type":"cmd_vel","src":"op","seq":0,"t_ms":0,"vx":NaN}',       # NaN
    b'{"v":1,"type":"cmd_vel","src":"op","seq":0,"t_ms":0,"vx":Infinity}',
    b'{"v":1,"type":"cmd_vel","src":"op","seq":0,"t_ms":0,"vx":null}',      # 必須フィールドが null
    b'{"v":1,"type":"params","src":"robot:1","seq":0,"t_ms":0,"values":{"kp":"x"}}',
    b'{"v":1,"type":"hello","src":5,"seq":0,"t_ms":0}',                      # src が数値
    b'{"v":1,"type":"hello","src":"robot:1","seq":0,"t_ms":0,"caps":[1,2]}',
    b'{"v":true,"type":"ping","src":"op","seq":0,"t_ms":0}',
    b'[' * 100000,
    b'\xff\xfe',
]


@pytest.mark.parametrize("raw", BAD_PACKETS)
def test_bad_packets_raise_only_protocol_error(raw):
    with pytest.raises(ProtocolError):
        decode(raw)


def test_receiver_survives_bad_packets():
    """壊れたパケットを受けても受信スレッドは止まらない."""
    received = []
    rx = UdpEndpoint("op", "127.0.0.1", 0, on_message=lambda env, addr: received.append(env)).start()
    tx = UdpEndpoint("robot:1", "127.0.0.1", 0)
    try:
        for raw in BAD_PACKETS[:9]:
            tx._sock.sendto(raw, ("127.0.0.1", rx.port))
        tx.send(Hello(robot_id=1), ("127.0.0.1", rx.port))
        deadline = time.monotonic() + 2.0
        while not received and time.monotonic() < deadline:
            time.sleep(0.01)
        assert received and rx.rx_errors >= 9
    finally:
        rx.close()
        tx.close()


def test_fit_world_state_drops_small_objects_first():
    from coco_link.protocol import fit_world_state
    ws = WorldState(frame=1, field=FieldSize(3, 2),
                    robots=[DetectedRobot(i, 1.2345, 0.9876, -1.2345, 0.5 + i / 100) for i in range(20)],
                    persons=[DetectedObject(1.2345, 0.9876, 0.15)] * 3,
                    obstacles=[DetectedObject(1.2345, 0.9876, 0.1)] * 5,
                    cargo=[DetectedObject(1.2345, 0.9876, 0.05)] * 5)
    with pytest.raises(ProtocolError):
        encode(ws, "vision")
    fit = fit_world_state(ws)
    assert len(encode(fit, "vision", 0xFFFFFFFF, 0xFFFFFFFF)) <= MAX_DATAGRAM
    assert len(fit.cargo) <= len(fit.obstacles) <= len(fit.persons)   # 小さい物から削る
    small = WorldState(robots=[DetectedRobot(1, 1.23456, 0, 0)])
    assert fit_world_state(small) is small                            # 収まるならそのまま


def test_sender_is_thread_safe():
    import threading
    s = Sender("op")
    seqs = []

    def worker():
        for _ in range(500):
            seqs.append(decode(s.encode(SetLed())).seq)
    ts = [threading.Thread(target=worker) for _ in range(4)]
    for t in ts:
        t.start()
    for t in ts:
        t.join()
    assert sorted(seqs) == list(range(2000))


# ---------------------------------------------------------------- 認証 (PROJECT_REVIEW F12)
def test_hmac_sign_and_verify():
    key = b"shared-secret"
    raw = encode(CmdVel(vx=0.1), "op", 5, 100, key)
    assert raw.endswith(b'"}') and b'"auth":"' in raw
    assert decode(raw, key).msg == CmdVel(vx=0.1)
    with pytest.raises(ProtocolError, match="missing auth"):
        decode(encode(CmdVel(vx=0.1), "op", 5, 100), key)          # タグなし
    with pytest.raises(ProtocolError, match="bad auth"):
        decode(raw.replace(b'"vx":0.1', b'"vx":0.4'), key)         # 改ざん
    with pytest.raises(ProtocolError, match="bad auth"):
        decode(encode(CmdVel(vx=0.1), "op", 5, 100, b"other"), key)
    assert decode(raw).msg == CmdVel(vx=0.1)                       # 鍵なしの受信側は auth を無視
    h = Hello(robot_id=1, mac="02:00:00:00:00:01")
    assert decode(encode(h, "robot:1", 0, 0, key), key).msg == h     # hello の mac（MAC アドレス）と混同しない


def test_authenticated_endpoint_rejects_replay_and_unsigned():
    received = []
    rx = UdpEndpoint("robot:1", "127.0.0.1", 0, on_message=lambda env, addr: received.append(env.seq),
                     auth_key="k").start()
    tx = UdpEndpoint("op", "127.0.0.1", 0, auth_key="k")
    plain = UdpEndpoint("op2", "127.0.0.1", 0)
    try:
        dst = ("127.0.0.1", rx.port)
        raw0 = tx.sender.encode(CmdVel(vx=0.1))
        tx._sock.sendto(raw0, dst)
        tx.send(CmdVel(vx=0.2), dst)
        tx._sock.sendto(raw0, dst)          # 録ったものの送り直し
        plain.send(CmdVel(vx=0.3), dst)      # 鍵を知らない
        deadline = time.monotonic() + 2.0
        while len(received) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        time.sleep(0.1)
        assert received == [0, 1] and rx.rx_errors == 2
    finally:
        rx.close()
        tx.close()
        plain.close()


def test_claim_roundtrip_and_owner_field():
    from coco_link.protocol import Claim
    env = decode(encode(Claim(session=1234, force=True), "op"))
    assert env.msg == Claim(session=1234, force=True)
    assert decode(encode(Telemetry(owner=99), "robot:1")).msg.owner == 99
