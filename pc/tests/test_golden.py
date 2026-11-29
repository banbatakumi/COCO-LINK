"""ファームウェア用ゴールデンテストベクタが参照実装と一致しているか (PROJECT_REVIEW F7).

失敗したら: 参照実装 (robot/firmware_model.py) を変えたのにベクタを作り直していない。
`python tools/gen_firmware_vectors.py` を実行してコミットし、C++ 実装も合わせること。
"""

import json

from coco_link.robot.golden import compare, default_path, generate


def test_committed_vectors_match_reference_model():
    expected = json.loads(default_path().read_text(encoding="utf-8"))
    errs = compare(expected, generate())
    assert not errs, "\n".join(errs[:10])


def test_vectors_cover_safety_behaviors():
    v = generate()
    by = {s["name"]: s for s in v["scenarios"]}
    assert by["cmd_vel_then_watchdog"]["ticks"][-1]["out"]["state"] == "IDLE"
    assert max(abs(d) for t in by["wheel_then_watchdog"]["ticks"][80:] for d in t["out"]["duty"]) < 0.2
    assert by["estop_latch_and_clear"]["ticks"][50]["out"]["state"] == "ESTOP"
    assert by["low_battery"]["ticks"][-1]["out"]["state"] == "LOW_BATT"
    assert by["runtime_fault"]["ticks"][-1]["out"]["state"] == "FAULT"
    assert "enc_stall_l" in by["encoder_stall"]["ticks"][140]["out"]["faults"]
    assert all(t["out"]["state"] != "RUNNING" for t in by["non_finite_ignored"]["ticks"])
    assert all(t["out"]["state"] != "RUNNING" for t in by["claim_gating"]["ticks"])
    assert '"vx":NaN' in by["non_finite_ignored"]["ticks"][5]["in"]["packets"][0]["raw"]
