"""画像の入力源: カメラ / 動画ファイル / 合成画像."""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Callable

import cv2
import numpy as np

from ..common.geometry import Pose2D
from .synthetic import SyntheticScene, render

log = logging.getLogger(__name__)


class LatestFrameGrabber:
    """別スレッドでフレームを読み続け、最新の 1 枚だけを保持する.

    処理（ArUco 検出など）がフレーム間隔より遅いと、ドライバ内のバッファに古いフレームが溜まり、
    次に読む 1 枚が数フレーム前のものになる。`CAP_PROP_BUFFERSIZE=1` は AVFoundation (macOS) や
    MSMF (Windows) では効かないことが多いので、読み出しを処理から切り離して常に最新だけを渡す。
    取得時刻はフレームが届いた直後に記録する（処理待ちの時間を遅延推定に含めるため）。
    """

    def __init__(self, read_fn: Callable[[], tuple[bool, np.ndarray | None]], name: str = "grab"):
        self._read_fn = read_fn
        self._cond = threading.Condition()
        self._frame: np.ndarray | None = None
        self._t = 0.0
        self._seq = 0           # 読めたフレームの通し番号
        self._taken = 0         # read() で渡した最後の番号
        self.dropped = 0        # 処理が追いつかず捨てたフレーム数
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=name, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._running:
            ok, frame = self._read_fn()
            t = time.monotonic()
            if not ok or frame is None:
                time.sleep(0.01)
                continue
            with self._cond:
                if self._seq > self._taken:
                    self.dropped += 1
                self._frame, self._t = frame, t
                self._seq += 1
                self._cond.notify_all()

    def read(self, timeout: float = 1.0) -> tuple[bool, np.ndarray | None, float]:
        """まだ渡していない最新フレームを返す（無ければ届くまで待つ）. 同じフレームは 2 回返さない."""
        with self._cond:
            if not self._cond.wait_for(lambda: self._seq > self._taken or not self._running, timeout):
                return False, None, time.monotonic()
            if not self._running or self._seq <= self._taken:
                return False, None, time.monotonic()
            self._taken = self._seq
            return True, self._frame, self._t

    def stop(self) -> None:
        self._running = False
        with self._cond:
            self._cond.notify_all()
        self._thread.join(timeout=2.0)


class CameraSource:
    """USB カメラ（読み出しは LatestFrameGrabber で別スレッド化）.

    走行中のロボットを見失う主因はモーションブラー（docs/vision.md §4.1）。
    - MJPG: 多くの USB カメラは非圧縮 (YUYV) だと 720p で 10 fps 程度に落ち、露光が長くなる
    - バッファ 1 枚: 古いフレームが溜まって遅延が増えるのを防ぐ（対応するバックエンドのみ）
    - exposure: 指定すると自動露光を切って固定する。値の意味はバックエンド依存
      （Windows DirectShow/MSMF: 2 の指数で秒, 例 -7 ≈ 8 ms / Linux V4L2: 100 µs 単位, 例 80 = 8 ms）。
      macOS (AVFoundation) は多くのカメラで効かないので、カメラ側のアプリ等で設定する
    """

    def __init__(self, index: int = 0, width: int = 1280, height: int = 720, exposure: float | None = None):
        self.cap = cv2.VideoCapture(index)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if exposure is not None:
            backend = self.cap.getBackendName() if self.cap.isOpened() else ""
            # 手動露光を表す値もバックエンドで異なる（V4L2: 1, DirectShow/MSMF: 0.25）
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1 if backend == "V4L2" else 0.25)
            if not self.cap.set(cv2.CAP_PROP_EXPOSURE, exposure):
                log.warning("camera %d (%s): 露光の設定に失敗（このバックエンドでは非対応の可能性）", index, backend)
        log.info("camera %d: %.0fx%.0f %.1f fps exposure=%s", index, self.cap.get(cv2.CAP_PROP_FRAME_WIDTH),
                 self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT), self.cap.get(cv2.CAP_PROP_FPS),
                 self.cap.get(cv2.CAP_PROP_EXPOSURE))
        self.name = f"camera {index}"
        self.grabber = LatestFrameGrabber(self.cap.read, name=f"grab-camera{index}")

    def read(self) -> tuple[bool, np.ndarray | None, float]:
        return self.grabber.read()

    def release(self) -> None:
        self.grabber.stop()
        self.cap.release()


class VideoSource:
    def __init__(self, path: str, loop: bool = True):
        self.cap = cv2.VideoCapture(path)
        self.loop = loop
        self.name = path
        self.fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0

    def read(self):
        ok, frame = self.cap.read()
        if not ok and self.loop:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        return ok, frame, time.monotonic()

    def release(self) -> None:
        self.cap.release()


class SyntheticSource:
    """ロボットが円を描いて動く合成映像（デモ・テスト用）."""

    def __init__(self, scene: SyntheticScene | None = None, n_robots: int = 3):
        self.scene = scene or SyntheticScene(tilt=0.04)
        self.n = n_robots
        self.t0 = time.monotonic()
        self.name = "synthetic"
        self.rng = np.random.default_rng(0)
        if not self.scene.objects:
            w, h = self.scene.field_cfg.width, self.scene.field_cfg.height
            self.scene.objects = [("person", w * 0.8, h * 0.7, 0.15), ("obstacle", w * 0.25, h * 0.3, 0.1),
                                  ("cargo", w * 0.7, h * 0.25, 0.06)]

    def read(self):
        t = time.monotonic() - self.t0
        w, h = self.scene.field_cfg.width, self.scene.field_cfg.height
        self.scene.robots = {}
        for i in range(self.n):
            a = 0.4 * t + 2 * math.pi * i / self.n
            self.scene.robots[i + 1] = Pose2D(w / 2 + 0.5 * math.cos(a), h / 2 + 0.5 * math.sin(a), a + math.pi / 2)
        img, _ = render(self.scene, self.rng)
        time.sleep(1 / 30)
        return True, img, time.monotonic()

    def release(self) -> None:
        pass
