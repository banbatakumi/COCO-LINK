"""tools/setup_robot.py の純粋関数（コマンド生成・show 解析・検証）のテスト. 実機は不要."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / "tools" / "setup_robot.py"
_spec = importlib.util.spec_from_file_location("setup_robot", _PATH)
setup_robot = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(setup_robot)

# firmware/src/main.cpp の printParams() の実際の出力
SHOW_STATIC = """robot_id=2 ssid=LAB-2.4G host=255.255.255.255 state=IDLE
ip=192.168.11.201 gw=192.168.11.1 mask=255.255.255.0 current=192.168.11.201
wheel_radius=0.021
"""
SHOW_DHCP = """robot_id=1 ssid=LAB-2.4G host=255.255.255.255 state=IDLE
ip=dhcp current=未接続
"""


def test_build_commands_order_puts_wifi_last():
    cmds = setup_robot.build_commands(robot_id=2, ip="192.168.11.201", host="192.168.11.22",
                                      wifi_ssid="LAB-2.4G", wifi_pass="secret")
    assert cmds == ["id 2", "ip 192.168.11.201", "host 192.168.11.22", "wifi LAB-2.4G secret"]


def test_build_commands_gateway_and_mask():
    assert setup_robot.build_commands(ip="10.0.5.20", gateway="10.0.5.254", mask="255.255.0.0") == [
        "ip 10.0.5.20 10.0.5.254 255.255.0.0"]
    # mask だけ指定したら gateway は既定の .1 で埋める（ファームが位置引数のため）
    assert setup_robot.build_commands(ip="10.0.5.20", mask="255.255.0.0") == ["ip 10.0.5.20 10.0.5.1 255.255.0.0"]
    assert setup_robot.build_commands(dhcp=True) == ["ip dhcp"]


@pytest.mark.parametrize("kwargs", [
    {"robot_id": 30},
    {"robot_id": -1},
    {"ip": "192.168.11.999"},
    {"ip": "192.168.11.2", "dhcp": True},
    {"gateway": "192.168.11.1"},
    {"host": "not-an-ip"},
    {"wifi_ssid": "my ssid", "wifi_pass": "x"},
    {"wifi_ssid": "LAB", "wifi_pass": ""},
])
def test_build_commands_rejects_invalid(kwargs):
    with pytest.raises(ValueError):
        setup_robot.build_commands(**kwargs)


def test_parse_show():
    s = setup_robot.parse_show(SHOW_STATIC)
    assert s == {"robot_id": "2", "ssid": "LAB-2.4G", "host": "255.255.255.255", "state": "IDLE",
                 "ip": "192.168.11.201", "gateway": "192.168.11.1", "mask": "255.255.255.0",
                 "current": "192.168.11.201"}
    d = setup_robot.parse_show(SHOW_DHCP)
    assert d["ip"] == "dhcp" and d["current"] == "未接続" and "gateway" not in d


def test_verify():
    s = setup_robot.parse_show(SHOW_STATIC)
    assert setup_robot.verify(s, robot_id=2, ip="192.168.11.201", wifi_ssid="LAB-2.4G") == []
    problems = setup_robot.verify(s, robot_id=3, dhcp=True)
    assert len(problems) == 2


def test_mask_password():
    assert setup_robot._mask_password("wifi LAB secret", "secret") == "wifi LAB ********"
