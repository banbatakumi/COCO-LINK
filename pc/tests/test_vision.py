"""ビジョン: 合成画像で ArUco 姿勢・色検出・キャリブレーションの精度を確認."""

import math

import numpy as np
import pytest

from coco_link.common.config import FieldConfig
from coco_link.common.geometry import Pose2D, wrap_angle
from coco_link.vision.calibration import FieldCalibration
from coco_link.vision.pipeline import VisionPipeline, draw_overlay
from coco_link.vision.synthetic import SyntheticScene, render

ROBOTS = {1: Pose2D(0.8, 0.6, 0.0), 2: Pose2D(1.6, 1.2, 2.0), 7: Pose2D(2.4, 0.5, -1.2)}
OBJECTS = [("person", 2.3, 1.5, 0.15), ("obstacle", 1.0, 1.4, 0.10), ("cargo", 1.8, 0.4, 0.06)]


@pytest.fixture(scope="module")
def field_cfg():
    return FieldConfig.load()


@pytest.mark.parametrize("tilt", [0.0, 0.05])
def test_robot_poses(field_cfg, tilt):
    img, _ = render(SyntheticScene(field_cfg=field_cfg, robots=ROBOTS, objects=OBJECTS, tilt=tilt))
    res = VisionPipeline(field_cfg, marker_height=0.0).process(img)
    assert res.calibrated
    found = {r.id: r for r in res.world.robots}
    assert set(found) == set(ROBOTS)
    for rid, truth in ROBOTS.items():
        r = found[rid]
        assert math.hypot(r.x - truth.x, r.y - truth.y) < 0.01, (rid, r, truth)
        assert abs(wrap_angle(r.th - truth.th)) < math.radians(3)


def test_color_objects(field_cfg):
    img, _ = render(SyntheticScene(field_cfg=field_cfg, robots=ROBOTS, objects=OBJECTS, tilt=0.03))
    ws = VisionPipeline(field_cfg, marker_height=0.0).process(img).world
    for kind, attr in (("person", "persons"), ("obstacle", "obstacles"), ("cargo", "cargo")):
        objs = getattr(ws, attr)
        assert len(objs) == 1, (kind, objs)
        _, x, y, r = next(o for o in OBJECTS if o[0] == kind)
        assert math.hypot(objs[0].x - x, objs[0].y - y) < 0.02
        assert objs[0].r == pytest.approx(r, rel=0.15)


def test_no_calibration_without_corners(field_cfg):
    img = np.full((480, 640, 3), 200, np.uint8)
    res = VisionPipeline(field_cfg).process(img)
    assert not res.calibrated and res.world.robots == []
    assert draw_overlay(img, res, None).shape == img.shape


def test_manual_calibration_and_parallax(tmp_path):
    c = FieldCalibration.from_points([[0, 0], [300, 0], [300, 200], [0, 200]], [[0, 0], [3, 0], [3, 2], [0, 2]],
                                     image_size=(300, 200), camera_height=2.0)
    assert c.to_field([[150, 100]])[0] == pytest.approx([1.5, 1.0])
    # 高さ 0.2 m の点は天底 (1.5, 1.0) に向かって 10 % 縮む
    assert c.to_field([[300, 200]], height=0.2)[0] == pytest.approx([1.5 + 1.5 * 0.9, 1.0 + 1.0 * 0.9])
    path = c.save(tmp_path / "calib.yaml")
    c2 = FieldCalibration.load(path)
    assert np.allclose(c2.H, c.H)


def test_publisher_reaches_operator(field_cfg):
    import time

    from coco_link.common.config import NetworkConfig
    from coco_link.fleet.fleet_manager import FleetManager
    from coco_link.fleet.world_model import WorldModel
    from coco_link.vision.publisher import VisionPublisher

    net = NetworkConfig(bind_host="127.0.0.1", operator_robot_port=0, operator_vision_port=0)
    fleet = FleetManager(net)
    wm = WorldModel(net, fleet).start()
    pub = VisionPublisher(NetworkConfig(operator_host="127.0.0.1", operator_vision_port=wm.endpoint.port,
                                        bind_host="127.0.0.1"))
    try:
        img, _ = render(SyntheticScene(field_cfg=field_cfg, robots=ROBOTS, objects=OBJECTS))
        pub.send(VisionPipeline(field_cfg).process(img).world)
        deadline = time.monotonic() + 2
        while wm.latest is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert wm.latest is not None and len(wm.latest.robots) == 3
    finally:
        pub.close()
        wm.close()
        fleet.close()


# ---------------------------------------------------------------- PROJECT_REVIEW L1 / O3 / O4 / F5
def test_latest_frame_grabber_drops_stale_frames():
    """処理が遅れている間に溜まったフレームは捨て、最新の 1 枚を返す（sleep に頼らない決定的なテスト）."""
    import threading
    import time

    from coco_link.vision.sources import LatestFrameGrabber

    class FakeCap:
        """テストが release() した数だけフレームを出すカメラ."""

        def __init__(self):
            self.n = 0
            self.sem = threading.Semaphore(0)

        def grab(self):
            if not self.sem.acquire(timeout=0.05):
                return False
            self.n += 1
            return True

        def retrieve(self):
            return True, np.full((2, 2), self.n, np.uint8)

        def release(self):
            pass

    def wait_for(cond):
        deadline = time.monotonic() + 3.0
        while not cond() and time.monotonic() < deadline:
            time.sleep(0.005)
        return cond()

    cap = FakeCap()
    g = LatestFrameGrabber(cap)
    try:
        cap.sem.release()
        ok, f1, _ = g.read()
        assert ok and int(f1[0, 0]) == 1
        for _ in range(10):                    # 処理が遅い間に 10 枚進む
            cap.sem.release()
        assert wait_for(lambda: cap.n == 11 and g._seq == 11)
        ok, f2, _ = g.read()
        assert ok and int(f2[0, 0]) == 11      # 溜まった古いものではなく最新
        assert g.dropped == 9
    finally:
        g.release()


def test_calibration_smoothing_reduces_corner_jitter(field_cfg):
    import cv2
    img, _ = render(SyntheticScene(field_cfg=field_cfg, robots=ROBOTS, objects=OBJECTS, tilt=0.03))
    rng = np.random.default_rng(0)

    def run(alpha):
        pipe = VisionPipeline(field_cfg, marker_height=0.0, calib_smoothing=alpha)
        xs = []
        for _ in range(30):
            shift = rng.normal(0, 0.7, 2)
            M = np.float32([[1, 0, shift[0]], [0, 1, shift[1]]])
            frame = cv2.warpAffine(img, M, (img.shape[1], img.shape[0]), borderMode=cv2.BORDER_REPLICATE)
            # ロボットは動かさず、四隅マーカーの検出だけが揺れる状況を作るため、校正後に元画像で測る
            pipe.process(frame)
            pipe.auto_calibrate = False
            xs.append(next(r.x for r in pipe.process(img).world.robots if r.id == 1))
            pipe.auto_calibrate = True
        return float(np.std(xs))
    assert run(0.2) < run(1.0)


def test_color_detection_on_half_scale_matches_full(field_cfg):
    img, _ = render(SyntheticScene(field_cfg=field_cfg, robots=ROBOTS, objects=OBJECTS, tilt=0.03))
    full = VisionPipeline(field_cfg, marker_height=0.0, color_scale=1.0).process(img).world
    half = VisionPipeline(field_cfg, marker_height=0.0, color_scale=0.5).process(img).world
    for attr in ("persons", "obstacles", "cargo"):
        a, b = getattr(full, attr)[0], getattr(half, attr)[0]
        assert math.hypot(a.x - b.x, a.y - b.y) < 0.01 and b.r == pytest.approx(a.r, rel=0.1)


def test_step_latencies():
    from coco_link.vision.latency import step_latencies
    times = [i / 60 for i in range(600)]          # 60 fps, 10 s
    commands = [1.0, 3.0, 5.0]
    bright = []
    for t in times:
        lit = any(c + 0.12 <= t < c + 1.0 for c in commands)    # 指令から 120 ms 後に明るくなる
        bright.append(200.0 if lit else 20.0)
    res = step_latencies(times, bright, commands)
    assert res.n == 3 and all(118 <= v <= 137 for v in res.samples_ms)
    assert "中央値" in res.summary()
