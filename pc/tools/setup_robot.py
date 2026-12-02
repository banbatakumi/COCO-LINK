"""USB シリアル経由でロボット（XIAO ESP32-C3）の台ごとの設定を書き込む.

ファームは全台共通のまま、robot_id・固定IP・Wi-Fi 資格情報だけを NVS に保存する
（docs/firmware_spec.md §9 のシリアルコマンドを順に送り、`show` の出力で確認する）。

例:
    python tools/setup_robot.py --show                          # 現在の設定を表示するだけ
    python tools/setup_robot.py --id 2 --ip 192.168.11.201      # 番号と固定IP
    python tools/setup_robot.py --id 3 --dhcp                   # DHCP に戻す
    python tools/setup_robot.py --id 2 --ip 192.168.11.201 --wifi-ssid MY-SSID
        # パスワードは環境変数 COCO_WIFI_PASS、無ければ対話入力（シェル履歴に残さないため引数では受けない）

ポートは Espressif の USB（VID 0x303A）を自動検出する。複数つないでいる場合は --port で指定する。
ポートを開くとロボットが再起動することがある（設定は NVS に残るので問題ない）。
"""

from __future__ import annotations

import argparse
import getpass
import ipaddress
import os
import re
import sys
import time

ESPRESSIF_VID = 0x303A
BAUD = 115200
ROBOT_ID_RANGE = (0, 29)  # firmware/src/main.cpp の PARAMETER_RANGES と同じ


# ------------------------------------------------------------------ 純粋関数（テスト対象）
def _check_ipv4(value: str, name: str) -> str:
    try:
        return str(ipaddress.IPv4Address(value))
    except ValueError as e:
        raise ValueError(f"{name} は IPv4 形式で指定してください: {value}") from e


def build_commands(robot_id: int | None = None, ip: str | None = None, gateway: str | None = None,
                   mask: str | None = None, dhcp: bool = False, host: str | None = None,
                   wifi_ssid: str | None = None, wifi_pass: str | None = None) -> list[str]:
    """送るシリアルコマンドを並べる. Wi-Fi は再接続を伴うので最後に送る."""
    if ip and dhcp:
        raise ValueError("--ip と --dhcp は同時に指定できません")
    if (gateway or mask) and not ip:
        raise ValueError("--gateway / --mask は --ip と一緒に指定してください")
    cmds: list[str] = []
    if robot_id is not None:
        lo, hi = ROBOT_ID_RANGE
        if not lo <= robot_id <= hi:
            raise ValueError(f"robot_id は {lo}〜{hi} です: {robot_id}")
        cmds.append(f"id {robot_id}")
    if ip:
        parts = [_check_ipv4(ip, "ip")]
        if gateway or mask:
            # ファームは位置引数なので、mask だけ指定されたときは gateway を既定値（.1）で埋める
            parts.append(_check_ipv4(gateway, "gateway") if gateway
                         else str(ipaddress.IPv4Address(int(ipaddress.IPv4Address(parts[0])) & ~0xFF | 1)))
        if mask:
            parts.append(_check_ipv4(mask, "mask"))
        cmds.append("ip " + " ".join(parts))
    elif dhcp:
        cmds.append("ip dhcp")
    if host:
        cmds.append(f"host {_check_ipv4(host, 'host')}")
    if wifi_ssid is not None:
        # ファームは最初の空白で SSID とパスワードを分けるので、空白入り SSID は設定できない
        if not wifi_ssid or " " in wifi_ssid:
            raise ValueError("SSID が空、または空白を含んでいます（ファームが対応していません）")
        if not wifi_pass:
            raise ValueError("Wi-Fi パスワードが空です")
        cmds.append(f"wifi {wifi_ssid} {wifi_pass}")
    return cmds


SHOW_HEAD = re.compile(r"robot_id=(\d+) ssid=(\S*) host=(\S+) state=(\S+)")
SHOW_IP = re.compile(r"^ip=(\S+)(?: gw=(\S+) mask=(\S+))? current=(\S+)", re.MULTILINE)


def parse_show(text: str) -> dict[str, str]:
    """`show` の出力から設定値を取り出す（最後に出たものを採用）."""
    out: dict[str, str] = {}
    for m in SHOW_HEAD.finditer(text):
        out.update(robot_id=m[1], ssid=m[2], host=m[3], state=m[4])
    for m in SHOW_IP.finditer(text):
        out.update(ip=m[1], current=m[4])
        if m[2]:
            out.update(gateway=m[2], mask=m[3])
    return out


def verify(settings: dict[str, str], robot_id: int | None = None, ip: str | None = None,
           gateway: str | None = None, mask: str | None = None, dhcp: bool = False,
           host: str | None = None, wifi_ssid: str | None = None) -> list[str]:
    """書き込んだ値が `show` に反映されているか. 食い違いのリストを返す."""
    expected: dict[str, str] = {}
    if robot_id is not None:
        expected["robot_id"] = str(robot_id)
    if ip:
        expected["ip"] = str(ipaddress.IPv4Address(ip))
        if gateway:
            expected["gateway"] = str(ipaddress.IPv4Address(gateway))
        if mask:
            expected["mask"] = str(ipaddress.IPv4Address(mask))
    if dhcp:
        expected["ip"] = "dhcp"
    if host:
        expected["host"] = str(ipaddress.IPv4Address(host))
    if wifi_ssid is not None:
        expected["ssid"] = wifi_ssid
    return [f"{k}: 期待 {v} / 実際 {settings.get(k, '(不明)')}"
            for k, v in expected.items() if settings.get(k) != v]


# ------------------------------------------------------------------ シリアル入出力
def find_port() -> str:
    from serial.tools import list_ports

    ports = [p for p in list_ports.comports() if p.vid == ESPRESSIF_VID]
    if not ports:
        raise SystemExit("ロボットが見つかりません。データ通信できる USB ケーブルでつないでください（--port で直接指定も可）")
    if len(ports) > 1:
        names = ", ".join(p.device for p in ports)
        raise SystemExit(f"ロボットが複数つながっています: {names}。--port で1台を指定してください")
    return ports[0].device


class RobotSerial:
    def __init__(self, port: str):
        import serial

        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = BAUD
        self.ser.timeout = 0.1
        # 開いた瞬間に DTR/RTS でリセットされるのを避ける（リセットされても後続処理は動く）
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.log = ""

    def read_for(self, seconds: float, until: str | None = None) -> str:
        """seconds 秒（until が出たらそこまで）受信して返す."""
        buf = ""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            chunk = self.ser.read(4096).decode("utf-8", "replace")
            if chunk:
                buf += chunk
                if until and until in buf:
                    break
        self.log += buf
        return buf

    def command(self, line: str, wait: float = 1.0) -> str:
        self.ser.write((line + "\n").encode())
        self.ser.flush()
        return self.read_for(wait)

    def close(self) -> None:
        self.ser.close()


def _mask_password(text: str, password: str | None) -> str:
    return text.replace(password, "********") if password else text


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="シリアルポート（省略時は自動検出）")
    ap.add_argument("--id", type=int, dest="robot_id", help="robot_id (0-29)")
    net = ap.add_mutually_exclusive_group()
    net.add_argument("--ip", help="固定IP（例 192.168.11.201）")
    net.add_argument("--dhcp", action="store_true", help="固定IPを消して DHCP に戻す")
    ap.add_argument("--gateway", help="ゲートウェイ（省略時は同じサブネットの .1）")
    ap.add_argument("--mask", help="サブネットマスク（省略時は 255.255.255.0）")
    ap.add_argument("--host", help="hello の送信先 operator_host（通常は不要。既定はブロードキャスト）")
    ap.add_argument("--wifi-ssid", help="Wi-Fi SSID。パスワードは COCO_WIFI_PASS か対話入力")
    ap.add_argument("--show", action="store_true", help="設定を変えずに現在値を表示する")
    ap.add_argument("--wait", type=float, default=20.0, help="Wi-Fi 接続を待つ秒数（0 で待たない）")
    args = ap.parse_args(argv)

    wifi_pass = None
    if args.wifi_ssid is not None:
        wifi_pass = os.environ.get("COCO_WIFI_PASS") or getpass.getpass(f"{args.wifi_ssid} のパスワード: ")
    try:
        cmds = [] if args.show else build_commands(args.robot_id, args.ip, args.gateway, args.mask, args.dhcp,
                                                   args.host, args.wifi_ssid, wifi_pass)
    except ValueError as e:
        ap.error(str(e))
    if not args.show and not cmds:
        ap.error("書き込む設定がありません（--id / --ip / --dhcp / --host / --wifi-ssid / --show）")

    port = args.port or find_port()
    print(f"ポート: {port}")
    robot = RobotSerial(port)
    try:
        robot.read_for(2.0, until="firmware ready")  # 起動直後ならメッセージを読み捨てる
        mark = len(robot.log)
        for cmd in cmds:
            reply = robot.command(cmd)
            shown = _mask_password(cmd, wifi_pass)
            lines = [ln for ln in reply.splitlines() if ln.strip() and "Preferences.cpp" not in ln]
            print(f"> {shown}\n  " + _mask_password("\n  ".join(lines) or "(応答なし)", wifi_pass))
        settings = parse_show(robot.command("show"))
        if args.show and settings.get("current") == "未接続" and settings.get("ssid") and args.wait > 0:
            # ポートを開くとボードがリセットされることがあるので、接続を待ってから表示し直す
            print(f"Wi-Fi 接続を待っています（最大 {args.wait:.0f} 秒）...")
            robot.read_for(args.wait, until="Wi-Fi接続:")
            settings = parse_show(robot.command("show"))
        if not settings:
            print("show の応答を読めませんでした。COCO-LINK のファームが書き込まれているか確認してください。")
            return 1
        print("現在の設定: " + "  ".join(f"{k}={v}" for k, v in settings.items()))
        problems = [] if args.show else verify(settings, args.robot_id, args.ip, args.gateway, args.mask,
                                               args.dhcp, args.host, args.wifi_ssid)
        if problems:
            print("設定が反映されていません:\n  " + "\n  ".join(problems))
            return 1
        reconnects = any(c.startswith(("ip ", "wifi ")) for c in cmds)
        if args.show or args.wait <= 0 or not reconnects:
            return 0
        # 再接続が速いと「Wi-Fi接続:」が show の応答より先に出ているので、受信済みログも見る。
        # 設定変更による最後の接続開始より後だけを見て、変更前の接続メッセージを誤検出しない
        sent = robot.log[mark:]
        text = sent[max(sent.rfind("Wi-Fi接続を開始"), 0):]
        if "Wi-Fi接続:" not in text:
            print(f"Wi-Fi 接続を待っています（最大 {args.wait:.0f} 秒）...")
            text += robot.read_for(args.wait, until="Wi-Fi接続:")
        m = re.search(r"Wi-Fi接続: (\S+)", text)
        if m:
            print(f"接続しました: {m[1]}")
            return 0
        if "DHCP" in text and "取得できません" in text:
            print("AP には接続しましたが DHCP で IP が取れません。--ip で固定IPを設定してください。")
        else:
            print("時間内に接続できませんでした。SSID・パスワード・アンテナを確認してください。")
        return 1
    finally:
        robot.close()


if __name__ == "__main__":
    sys.exit(main())
