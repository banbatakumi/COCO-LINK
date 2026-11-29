"""観測値の平滑化フィルタ（純粋な計算. docs/control.md §4.4）."""

from __future__ import annotations

from ..common.geometry import Vec2


class AlphaBetaFilter2D:
    """位置と速度を推定する α-β フィルタ（一定速度モデルの定常カルマンフィルタに相当）.

    予測:   p⁻ = p + v·dt
    更新:   r = z - p⁻,   p = p⁻ + α r,   v = v + (β/dt) r
    α が大きいほど観測を信じる（追従が速いがノイズが残る）。β は速度の追従の速さ。
    観測が reset_dist 以上飛んだら（別の人に乗り換えた等）その位置から初期化する。
    """

    def __init__(self, alpha: float = 0.5, beta: float = 0.1, reset_dist: float = 0.5):
        self.alpha = alpha
        self.beta = beta
        self.reset_dist = reset_dist
        self.pos: Vec2 | None = None
        self.vel = Vec2()

    def reset(self) -> None:
        self.pos = None
        self.vel = Vec2()

    def update(self, z: Vec2, dt: float) -> Vec2:
        if self.pos is None or (z - self.pos).norm() > self.reset_dist or dt <= 0:
            self.pos, self.vel = z, Vec2()
            return z
        pred = self.pos + self.vel * dt
        r = z - pred
        self.pos = pred + r * self.alpha
        self.vel = self.vel + r * (self.beta / dt)
        return self.pos
