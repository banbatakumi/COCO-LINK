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



def _motion_blur(img: np.ndarray, length: int, angle: float) -> np.ndarray:
    """露光中にロボットが length [px] 動いたときのモーションブラー."""
    import cv2
    k = np.zeros((length + 1, length + 1), np.float32)
    c, dx, dy = length / 2, math.cos(angle) * length / 2, math.sin(angle) * length / 2
    cv2.line(k, (round(c - dx), round(c - dy)), (round(c + dx), round(c + dy)), 1, 1)
    return cv2.filter2D(img, -1, k / k.sum())


def test_robot_detection_with_motion_blur(field_cfg):
    """走行中のブラー（4 px ≒ 0.3 m/s × 露光 33 ms）でも大半のフレームで見失わず、別 ID と読み違えない."""
    import cv2

    from coco_link.vision.aruco_tracker import ArucoTracker
    rng = np.random.default_rng(1)
    tracker = ArucoTracker(field_cfg.aruco_dict)
    hit = total = 0
    for _ in range(15):
        th = rng.uniform(-math.pi, math.pi)
        robots = {i: Pose2D(0.5 + 0.5 * i, 1.0, th) for i in range(1, 5)}
        img, _ = render(SyntheticScene(field_cfg=field_cfg, robots=robots, tilt=0.04, px_per_m=390), rng)
        img = _motion_blur(img, 4, rng.uniform(0, math.pi))
        ids = set(tracker.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)))
        assert ids <= set(robots) | set(field_cfg.corner_marker_ids)
        hit += len(ids & set(robots))
        total += len(robots)
    assert hit / total >= 0.8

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


def test_estimate_marker_offset_from_spin():
    import math

    import numpy as np

    from coco_link.vision.marker_offset import estimate_marker_offset, spin_windows

    # 回転中心 (1.0, 1.0) でその場旋回、マーカーは前方 0.10 m・左 0.02 m
    t = np.arange(0.0, 2.0, 1 / 30)
    th = 1.5 * t
    x = 1.0 + 0.10 * np.cos(th) - 0.02 * np.sin(th)
    y = 1.0 + 0.10 * np.sin(th) + 0.02 * np.cos(th)
    cmd_t = np.arange(0.0, 2.0, 0.05)
    wins = spin_windows(cmd_t, np.zeros_like(cmd_t), np.full_like(cmd_t, 1.5), delay=0.0)
    fits = estimate_marker_offset(t, np.column_stack([x, y, np.array([math.remainder(a, math.tau) for a in th])]), wins)
    assert len(fits) == 1
    assert fits[0].offset_x == pytest.approx(0.10, abs=1e-6)
    assert fits[0].offset_y == pytest.approx(0.02, abs=1e-6)
    assert (fits[0].center_x, fits[0].center_y) == pytest.approx((1.0, 1.0), abs=1e-6)


def test_latest_frame_grabber_drops_stale_frames():
    """処理が遅くても、溜まった古いフレームではなく最新の 1 枚を返し、同じフレームは 2 回返さない."""
    import itertools
    import time

    from coco_link.vision.sources import LatestFrameGrabber

    counter = itertools.count()

    def fake_read():                    # 100 fps のカメラ
        time.sleep(0.01)
        return True, np.full((2, 2), next(counter), dtype=np.int64)

    g = LatestFrameGrabber(fake_read)
    try:
        ok, f1, t1 = g.read()
        assert ok
        time.sleep(0.1)                 # 遅い処理の間に約 10 フレーム進む
        ok, f2, t2 = g.read()
        assert ok and int(f2[0, 0]) - int(f1[0, 0]) >= 5
        assert time.monotonic() - t2 < 0.03     # 返したのは届いたばかりのフレーム
        assert g.dropped >= 5
        ok, f3, _ = g.read()
        assert ok and int(f3[0, 0]) > int(f2[0, 0])
    finally:
        g.stop()
    ok, _, _ = g.read(timeout=0.05)
    assert not ok
