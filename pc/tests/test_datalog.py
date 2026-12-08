import subprocess
import sys
from pathlib import Path

from coco_link.datalog import McapLogger, read_mcap
from coco_link.datalog.mcap_logger import json_schema
from coco_link.protocol import messages as m


def test_json_schema_from_dataclass():
    s = json_schema(m.Telemetry)
    assert s["properties"]["imu"]["properties"]["gz"] == {"type": "number"}
    assert s["properties"]["us_front_m"]["anyOf"][1] == {"type": "null"}


def test_write_and_read(tmp_path):
    log = McapLogger()
    path = log.start(tmp_path / "t.mcap")
    log.write_message("/robot/1/telemetry", m.Telemetry(robot_id=1, batt_v=4.9), {"robot_t_ms": 10})
    log.write_message("/vision/world_state", m.WorldState(robots=[m.DetectedRobot(1, 0.5, 0.5, 0.1)]))
    log.write("/core/event", "coco_link.event", {"type": "object"}, {"event": "estop"})
    assert log.stop() == path
    msgs = list(read_mcap(path))
    assert [t for t, _, _ in msgs] == ["/robot/1/telemetry", "/vision/world_state", "/core/event"]
    assert msgs[0][2]["batt_v"] == 4.9 and msgs[0][2]["robot_t_ms"] == 10
    assert msgs[1][2]["robots"][0]["x"] == 0.5


def test_mcap_to_csv(tmp_path):
    log = McapLogger()
    path = log.start(tmp_path / "t.mcap")
    for i in range(3):
        log.write_message("/robot/2/telemetry", m.Telemetry(robot_id=2, batt_v=4.0 + i))
    log.stop()
    tool = Path(__file__).resolve().parents[1] / "tools" / "mcap_to_csv.py"
    subprocess.run([sys.executable, str(tool), str(path), "--out", str(tmp_path / "csv")], check=True)
    text = (tmp_path / "csv" / "robot_2_telemetry.csv").read_text(encoding="utf-8-sig")
    assert "imu.gz" in text.splitlines()[0]
    assert len(text.strip().splitlines()) == 4


def test_latency_analyze():
    from coco_link.datalog.latency import analyze

    def tel(wl, duty, robot_t_ms=None):
        d = {"enc": {"wl": wl, "wr": wl}, "applied": {"left": duty, "right": duty}, "rssi": -60}
        if robot_t_ms is not None:
            d["robot_t_ms"] = robot_t_ms
        return d

    recs = [
        ("/robot/1/cmd/ping", 0.000, {"nonce": 7}),
        ("/robot/1/pong", 0.008, {"nonce": 7}),
        ("/robot/1/cmd/cmd_vel", 1.000, {"vx": 0.0, "wz": 0.0}),
        ("/robot/1/telemetry", 1.010, tel(0.0, 0.0)),
        ("/robot/1/cmd/cmd_vel", 1.020, {"vx": 0.1, "wz": 0.0}),     # 停止から発進
        ("/robot/1/telemetry", 1.035, tel(0.0, 0.3)),
        ("/robot/1/telemetry", 1.080, tel(3.0, 0.3)),
        ("/vision/world_state", 1.100, {"latency_ms": 60.0, "robots": []}),
        ("/vision/world_state", 1.133, {"latency_ms": 62.0, "robots": []}),
    ]
    st = analyze(recs, 1)
    assert st.rtt_ms == [8.0]
    assert [round(v) for v in st.to_applied_ms] == [15]
    assert [round(v) for v in st.to_motion_ms] == [60]
    assert st.vision_latency_ms == [60.0, 62.0]
    assert [round(v) for v in st.vision_interval_ms] == [33]
    assert st.rssi_dbm == [-60.0] * 3


def test_latency_telemetry_loss_and_jitter():
    from coco_link.datalog.latency import analyze

    # ロボット時刻 20 ms ごとに 10 個送信し 2 個が欠落、最後の 1 個は 30 ms 余分に遅れて届く
    sent = [1000 + 20 * k for k in range(10)]
    got = [rt for rt in sent if rt not in (1040, 1100)]
    recs = [("/robot/1/telemetry", 100.0 + rt / 1000.0 + (0.030 if rt == got[-1] else 0.0),
             {"enc": {}, "applied": {}, "rssi": -80, "robot_t_ms": rt}) for rt in got]
    st = analyze(recs, 1)
    assert st.telemetry_rx == 8 and st.telemetry_expected == 10
    assert abs(st.telemetry_loss - 0.2) < 1e-9
    assert [round(v) for v in st.owd_var_ms] == [0] * 7 + [30]
