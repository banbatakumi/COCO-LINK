"""画像の入力源: カメラ / 動画ファイル / 合成画像."""

from __future__ import annotations

import math
import sys
import threading
import time

import cv2
import numpy as np

from ..common.geometry import Pose2D
from .synthetic import SyntheticScene, render


class LatestFrameGrabber:
    """カメラから常に読み続け、最新の 1 枚だけを保持する（PROJECT_REVIEW L1）.

    OpenCV の VideoCapture はドライバ内に数フレーム溜める。処理がカメラの fps に追いつかないと
    古い画像を順に処理することになり、遅延が 100 ms 以上に膨らむ。専用スレッドで grab() し続け、
    処理側は最新の 1 枚だけを受け取る（古いものは捨てる）。撮像時刻は grab() が返った時刻で近似する。
    """

    def __init__(self, cap, name: str = "grabber"):
        self.cap = cap
        self._lock = threading.Condition()
        self._frame: np.ndarray | None = None
        self._t = 0.0
        self._seq = 0
        self._read_seq = 0
        self.dropped = 0
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=name, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._running:
            if not self.cap.grab():
                time.sleep(0.01)
                continue
            t = time.monotonic()
            ok, frame = self.cap.retrieve()
            if not ok:
                continue
            with self._lock:
                if self._seq != self._read_seq:
                    self.dropped += 1         # 処理が追いつかず読まれなかったフレーム
                self._frame, self._t = frame, t
                self._seq += 1
                self._lock.notify_all()

    def read(self, timeout: float = 1.0) -> tuple[bool, np.ndarray | None, float]:
        """前回より新しいフレームを待って返す."""
        with self._lock:
            if not self._lock.wait_for(lambda: self._seq != self._read_seq or not self._running, timeout):
                return False, None, time.monotonic()
            self._read_seq = self._seq
            return self._frame is not None, self._frame, self._t

    def release(self) -> None:
        self._running = False
        with self._lock:
            self._lock.notify_all()
        self._thread.join(timeout=1.0)
        self.cap.release()


class CameraSource:
    """USB カメラ.

    遅延を減らす設定（効くかどうかはカメラとドライバ次第）:
      - CAP_PROP_BUFFERSIZE=1 でドライバ内のバッファを最小に
      - MJPG で USB 帯域に余裕を持たせ、高い fps を出す
      - 露出を固定（exposure を指定）すると、モーションブラーと自動露出による明るさの揺れを抑えられる
    さらに LatestFrameGrabber で、常に最新の 1 枚だけを処理する。
    """

    def __init__(self, index: int = 0, width: int = 1280, height: int = 720, fps: float = 60.0,
                 exposure: float | None = None, latest_only: bool = True):
        backend = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
        cap = cv2.VideoCapture(index, backend)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if exposure is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25 if sys.platform != "win32" else 0)  # 手動露出
            cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
        self.cap = cap
        self.name = f"camera {index}"
        self.grabber = LatestFrameGrabber(cap, name=f"cam{index}") if latest_only else None

    def read(self) -> tuple[bool, np.ndarray | None, float]:
        if self.grabber is not None:
            return self.grabber.read()
        ok, frame = self.cap.read()
        return ok, frame, time.monotonic()

    @property
    def dropped(self) -> int:
        return self.grabber.dropped if self.grabber else 0

    def release(self) -> None:
        if self.grabber is not None:
            self.grabber.release()
        else:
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
