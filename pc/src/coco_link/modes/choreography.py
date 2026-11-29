"""振付（タイムライン）モード: YAML に書いた時刻ごとの隊形・LED・ブザーを順に再生するパフォーマンス.

  - 振付ファイルは pc/choreo/*.yaml（書式は choreo/demo.yaml と docs/control.md §8）
  - 内部ではフォーメーションモードを 1 つ持ち、キーフレームの時刻が来たらそのパラメータを書き換える
    （隊形の割り当て・回避・到着判定はフォーメーションモードそのもの）
  - bpm を書くと t の単位が拍になり、曲のテンポに合わせて振付を作れる
  - 時刻は制御周期の dt を積算する（モードは時計を直接読まない）
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

from ..common.config import load_yaml, project_root
from ..control.formation import SHAPES
from .base import Mode, RobotCommand, param
from .formation import FormationMode
from .registry import register_mode

PATTERNS = ("solid", "blink", "breath", "rainbow")
KNOWN_KEYS = {"t", "shape", "spacing", "center", "heading", "rotate", "speed", "led", "buzzer"}


def choreo_dir() -> Path:
    return project_root() / "choreo"


def available_files() -> tuple[str, ...]:
    files = sorted(p.name for p in choreo_dir().glob("*.yaml")) if choreo_dir().is_dir() else []
    return tuple(files) or ("demo.yaml",)


@dataclass
class Keyframe:
    t: float                                   # [s]（bpm 指定時は拍を秒に直した値）
    formation: dict[str, Any] = field(default_factory=dict)   # FormationMode.Params への上書き
    led: tuple[int, int, int, str] | None = None
    buzzer: str | None = None


@dataclass
class Choreography:
    name: str
    steps: list[Keyframe]
    loop: bool = True

    @property
    def duration(self) -> float:
        return self.steps[-1].t if self.steps else 0.0


def parse_choreography(data: dict) -> Choreography:
    """YAML の内容を検証して Choreography にする. 間違いは ValueError（どのステップか分かるように）."""
    bpm = data.get("bpm")
    scale = 60.0 / float(bpm) if bpm else 1.0
    steps: list[Keyframe] = []
    for i, raw in enumerate(data.get("steps") or []):
        where = f"steps[{i}]"
        if not isinstance(raw, dict) or "t" not in raw:
            raise ValueError(f"{where}: t がありません")
        unknown = set(raw) - KNOWN_KEYS
        if unknown:
            raise ValueError(f"{where}: 知らない項目 {sorted(unknown)}")
        kf = Keyframe(t=float(raw["t"]) * scale)
        if steps and kf.t < steps[-1].t:
            raise ValueError(f"{where}: t が前のステップより小さい")
        f = kf.formation
        if "shape" in raw:
            if raw["shape"] not in SHAPES:
                raise ValueError(f"{where}: shape は {SHAPES} のどれか")
            f["shape"] = raw["shape"]
        if "spacing" in raw:
            f["spacing"] = float(raw["spacing"])
        if "center" in raw:
            f["center_x"], f["center_y"] = (float(v) for v in raw["center"])
        if "heading" in raw:
            f["heading_deg"] = float(raw["heading"])
        if "rotate" in raw:
            f["rotate_dps"] = float(raw["rotate"])
        if "speed" in raw:
            f["max_speed"] = float(raw["speed"])
        if "led" in raw:
            r, g, b, pattern = raw["led"]
            if pattern not in PATTERNS:
                raise ValueError(f"{where}: led の pattern は {PATTERNS} のどれか")
            kf.led = (int(r), int(g), int(b), str(pattern))
        if "buzzer" in raw and raw["buzzer"]:
            kf.buzzer = str(raw["buzzer"])
        steps.append(kf)
    if not steps:
        raise ValueError("steps が空です")
    return Choreography(name=str(data.get("name", "")), steps=steps, loop=bool(data.get("loop", True)))


def load_choreography(path: str | Path) -> Choreography:
    return parse_choreography(load_yaml(path))


@register_mode
class ChoreographyMode(Mode):
    name = "振付（タイムライン）"
    description = ("choreo/*.yaml に書いた振付（時刻ごとの隊形・LED・ブザー）を再生する。"
                   "bpm を書くと拍で時刻を指定できる。")

    @dataclass
    class Params:
        file: str = param(available_files()[0], "振付ファイル", choices=available_files())
        loop: bool = param(True, "繰り返す（ファイルの loop より優先）")
        tempo: float = param(1.0, "テンポ倍率", min=0.25, max=4.0, step=0.05)

    def __init__(self, params=None, choreography: Choreography | None = None):
        super().__init__(params)
        self.choreo = choreography
        self.formation = FormationMode()
        self.t = 0.0
        self.index = -1
        self.led: tuple[int, int, int, str] | None = None
        self.error = ""

    def on_start(self, world) -> None:
        self.error = ""
        if self.choreo is None:
            try:
                self.choreo = load_choreography(choreo_dir() / self.params.file)
            except (OSError, ValueError, TypeError) as e:
                self.error = f"振付ファイルを読めません: {e}"
        self.t = 0.0
        self.index = -1
        self.led = None
        self.formation = FormationMode()
        self.formation.on_start(world)
        self.viz = self.formation.viz

    def update_params(self, params) -> None:
        if params.file != self.params.file:
            self.choreo = None
        super().update_params(params)

    def _apply(self, kf: Keyframe, cmds_buzzer: list[str]) -> None:
        fp = replace(self.formation.params, **kf.formation) if kf.formation else self.formation.params
        self.formation.update_params(fp)
        if kf.led is not None:
            self.led = kf.led
        if kf.buzzer:
            cmds_buzzer.append(kf.buzzer)

    def step(self, world, dt):
        if self.error or self.choreo is None:
            self.status = self.error or "振付が読み込まれていません"
            return {rid: RobotCommand() for rid in world.usable_robots()}
        ch = self.choreo
        self.t += dt * self.params.tempo
        if self.t > ch.duration and ch.duration > 0:
            if self.params.loop and ch.loop:
                self.t -= ch.duration
                self.index = -1
            else:
                self.status = f"振付「{ch.name}」終了"
                return {rid: RobotCommand() for rid in world.usable_robots()}
        buzz: list[str] = []
        while self.index + 1 < len(ch.steps) and ch.steps[self.index + 1].t <= self.t:
            self.index += 1
            self._apply(ch.steps[self.index], buzz)
        cmds = self.formation.step(world, dt)
        for c in cmds.values():
            if self.led is not None:
                c.led = self.led
            if buzz:
                c.buzzer = buzz[-1]
        n = len(ch.steps)
        self.status = (f"振付「{ch.name}」 ステップ {self.index + 1}/{n}  t={self.t:.1f}/{ch.duration:.0f} s  "
                       f"[{self.formation.status}]")
        return cmds
