"""end-to-end 遅延（LED 点灯指令 → カメラで明るくなるまで）を実測する (docs/vision.md §遅延の実測).

    python tools/measure_latency.py --camera 0 --robot 1 --trials 20

操作GUI (coco-operator) を止めてから実行する（このツールが operator の代わりに 50000 番で hello を受け、
ロボットへ set_led を送る）。ロボットは天井カメラに映る場所に置き、部屋を少し暗くすると測りやすい。
結果の中央値を `VisionPipeline(camera_latency_ms=...)` の目安にする（ただし指令の Wi-Fi 遅延も含む値なので、
operator の表示する RTT/2 を引いた値がカメラ側の遅延）。
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from coco_link.common.config import FieldConfig, NetworkConfig  # noqa: E402
from coco_link.net import UdpEndpoint  # noqa: E402
from coco_link.protocol import messages as m  # noqa: E402
from coco_link.vision.aruco_tracker import ArucoTracker  # noqa: E402
from coco_link.vision.latency import ring_brightness, step_latencies  # noqa: E402
from coco_link.vision.sources import CameraSource  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--robot", type=int, required=True, help="ロボット ID（= ArUco ID）")
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    args = ap.parse_args()

    net = NetworkConfig.load()
    robot_addr: list = []
    ep = UdpEndpoint("op", net.bind_host, net.operator_robot_port,
                     auth_key=net.auth_key,
                     on_message=lambda env, addr: robot_addr.append(addr)
                     if isinstance(env.msg, m.Hello) and env.msg.robot_id == args.robot else None).start()
    cam = CameraSource(args.camera, args.width, args.height)
    tracker = ArucoTracker(FieldConfig.load().aruco_dict)
    print("ロボットの hello を待っています…")
    deadline = time.monotonic() + 10
    while not robot_addr and time.monotonic() < deadline:
        time.sleep(0.1)
    if not robot_addr:
        print("ロボットが見つかりません")
        return 1
    addr = robot_addr[-1]
    times, bright, commands = [], [], []
    center, side = None, 0.0
    phase_t = time.monotonic()
    on = False
    trial = 0
    ep.send(m.SetLed(0, 0, 0, "solid"), addr)
    while trial < args.trials:
        ok, frame, t = cam.read()
        if not ok:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        mk = tracker.detect(gray).get(args.robot)
        if mk is not None:
            center = tuple(mk.mean(axis=0))
            side = float(sum(((mk[(i + 1) % 4] - mk[i]) ** 2).sum() ** 0.5 for i in range(4)) / 4)
        if center is None:
            continue
        times.append(t)
        bright.append(ring_brightness(gray, center, side * 0.75, side * 1.6))
        now = time.monotonic()
        if now - phase_t > 0.8:            # 0.8 s ごとに 消灯 ⇄ 点灯
            phase_t = now
            on = not on
            ep.send(m.SetLed(255, 255, 255, "solid") if on else m.SetLed(0, 0, 0, "solid"), addr)
            if on:
                commands.append(time.monotonic())
                trial += 1
        ep.send(m.Ping(nonce=trial), addr)  # operator 役として latch を保つ
    time.sleep(0.7)
    res = step_latencies(times, bright, commands)
    print(res.summary())
    cam.release()
    ep.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
