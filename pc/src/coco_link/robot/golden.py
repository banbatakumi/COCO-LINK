"""ファームウェア用のゴールデンテストベクタ（PROJECT_REVIEW F7）.

参照実装 FirmwareModel に「受信パケット（UDP の生バイト列）＋ センサ入力」を 10 ms ごとに与え、
出力（モータ duty・状態・故障）を記録した JSON を作る。ESP32 の C++ 実装は、同じ入力を
PlatformIO の native テスト（`pio test -e native`）で流し、出力が許容誤差内で一致することを確かめる
（firmware_spec §12）。参照実装を変えたら `python tools/gen_firmware_vectors.py` で作り直してコミットする。

入力はあらかじめ Python 側の物理モデル（公称パラメータ・ノイズなし）で閉ループに回して作っておくので、
C++ 側はプラントを持たなくてよい（記録された入力を順に与え、出力を比べるだけ）。
"""

from __future__ import annotations

import json
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

from ..protocol import encode
from ..protocol import messages as m
from ..robot.params import RobotParams
from ..robot.plant import DiffDrivePlant
from .firmware_model import CONTROL_HZ, FirmwareModel, SensorInputs

VECTOR_VERSION = 1
DT = 1.0 / CONTROL_HZ
OP_A = "10.0.0.10:50000"     # 送信元（制御権の試験用に 2 つ）
OP_B = "10.0.0.20:50000"

# 許容誤差（C++ は float32 なので duty は少し緩める）
TOLERANCE = {"duty": 2e-3, "omega": 1e-2, "batt_v": 1e-3}


@dataclass
class Step:
    """1 制御周期: この周期の前に届くパケットと、センサの上書き."""

    packets: list[tuple[str, m.Message]] = field(default_factory=list)   # (送信元, メッセージ)
    batt_v: float | None = None
    faults: list[str] | None = None
    freeze_encoder: bool = False


Scenario = Callable[[int], Step]    # 周期番号 → Step


def _every(n: int, k: int, msg: m.Message, sender: str = OP_A) -> list[tuple[str, m.Message]]:
    return [(sender, msg)] if k % n == 0 else []


SCENARIOS: dict[str, tuple[int, Scenario]] = {
    # 名前: (周期数, 周期ごとの入力)
    "boot_idle": (20, lambda k: Step()),
    "cmd_vel_then_watchdog": (150, lambda k: Step(_every(5, k, m.CmdVel(0.2, 0.0)) if k < 80 else [])),
    "rotate": (80, lambda k: Step(_every(5, k, m.CmdVel(0.0, 2.0)))),
    "wheel_then_watchdog": (140, lambda k: Step(
        _every(5, k, m.CmdVel(0.3, 0.0)) if k < 50 else _every(5, k, m.CmdWheel(0.0, 0.0)) if k < 80 else [])),
    "estop_latch_and_clear": (100, lambda k: Step(
        _every(5, k, m.CmdVel(0.2, 0.0)) + ([(OP_A, m.EStop())] if k == 30 else [])
        + ([(OP_A, m.ClearEStop())] if k == 70 else []))),
    "low_battery": (320, lambda k: Step(batt_v=4.0 if k > 10 else 4.8)),
    "runtime_fault": (60, lambda k: Step(_every(5, k, m.CmdVel(0.2, 0.0)), faults=["enc_r"] if k >= 30 else [])),
    "encoder_stall": (160, lambda k: Step(_every(5, k, m.CmdWheel(0.8, 0.8)) + (
        [(OP_A, m.ClearEStop())] if k == 150 else []), freeze_encoder=True)),
    "non_finite_ignored": (40, lambda k: Step([(OP_A, m.CmdVel(float("nan"), 0.0))] if k == 5 else [])),
    "claim_gating": (80, lambda k: Step(
        ([(OP_A, m.Claim(session=11))] if k == 2 else [])
        + _every(5, k, m.CmdVel(0.2, 0.0), OP_B)                         # 制御権がないので無視される
        + ([(OP_B, m.EStop())] if k == 50 else []))),                    # 非常停止は誰からでも
}


def _raw(msg: m.Message, seq: int) -> str:
    """送信される UDP ペイロード（NaN はわざと JSON の NaN として埋め込む: 捨てられることの試験）."""
    if any(isinstance(v, float) and v != v for v in vars(msg).values()):
        return '{"v":1,"type":"cmd_vel","src":"op","seq":' + str(seq) + ',"t_ms":0,"vx":NaN,"wz":0.0}'
    return encode(msg, "op", seq, 0).decode()


def run_scenario(name: str) -> dict:
    n, scen = SCENARIOS[name]
    params = RobotParams()
    fw = FirmwareModel(1, {"wheel_radius": params.wheel_radius, "tread": params.tread})
    plant = DiffDrivePlant(params)
    ticks = []
    seq = 0
    frozen = (0, 0)
    for k in range(n):
        st = scen(k)
        packets = []
        for sender, msg in st.packets:
            packets.append({"from": sender, "raw": _raw(msg, seq)})
            seq += 1
            fw.handle_message(msg, sender)        # 参照実装は decode 済みのメッセージを受ける
        batt = 4.8 if st.batt_v is None else st.batt_v
        el, er = frozen if st.freeze_encoder else plant.encoder_raw()
        if not st.freeze_encoder:
            frozen = (el, er)
        sens = SensorInputs(enc_raw_l=el, enc_raw_r=er, batt_adc_v=batt / fw.params["batt_div_ratio"],
                            faults=list(st.faults or []))
        duty = fw.tick(DT, sens)
        plant.step(*duty, batt_v=batt, dt=DT, move_pose=False)
        ticks.append({
            "in": {"packets": packets, "enc_raw": [el, er], "batt_adc_v": round(sens.batt_adc_v, 6),
                   "faults": sens.faults},
            "out": {"duty": [round(duty[0], 6), round(duty[1], 6)], "state": fw.state,
                    "faults": list(fw.faults), "omega": [round(w, 6) for w in fw._omega],
                    "batt_v": round(fw.batt_v, 6), "owner": fw.owner_session},
        })
    return {"name": name, "dt": DT, "params": {k: v for k, v in fw.params.items()}, "ticks": ticks}


def generate() -> dict:
    return {"version": VECTOR_VERSION, "protocol": m.PROTOCOL_VERSION, "tolerance": TOLERANCE,
            "note": "firmware_spec §12。pc/tools/gen_firmware_vectors.py で生成（手で編集しない）",
            "scenarios": [run_scenario(name) for name in SCENARIOS]}


def default_path() -> Path:
    from ..common.config import project_root
    return project_root().parent / "firmware" / "test_vectors" / "firmware_model_v1.json"


def write(path: Path | None = None) -> Path:
    path = path or default_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(generate(), ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")
    return path


def compare(expected: dict, actual: dict) -> list[str]:
    """2 つのベクタ集合の出力を許容誤差つきで比べ、違いを列挙する（C++ 側のテストランナーと同じ判定）."""
    errs: list[str] = []
    tol = expected.get("tolerance", TOLERANCE)
    for se, sa in zip(expected["scenarios"], actual["scenarios"], strict=True):
        for k, (te, ta) in enumerate(zip(se["ticks"], sa["ticks"], strict=True)):
            oe, oa = te["out"], ta["out"]
            where = f"{se['name']}[{k}]"
            if oe["state"] != oa["state"] or oe["faults"] != oa["faults"] or oe["owner"] != oa["owner"]:
                errs.append(f"{where}: state/faults/owner {oe['state']},{oe['faults']} != {oa['state']},{oa['faults']}")
            for key in ("duty", "omega"):
                for a, b in zip(oe[key], oa[key], strict=True):
                    if abs(a - b) > tol[key]:
                        errs.append(f"{where}: {key} {oe[key]} != {oa[key]}")
                        break
            if abs(oe["batt_v"] - oa["batt_v"]) > tol["batt_v"]:
                errs.append(f"{where}: batt_v {oe['batt_v']} != {oa['batt_v']}")
    return errs
