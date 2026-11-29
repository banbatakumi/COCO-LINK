"""経路計画: 占有格子 + A* + 経路の平滑化（純粋な計算. docs/control.md §6）.

1. フィールドを一辺 res [m] のマス目（占有格子）に区切り、障害物（円）を「ロボット半径 + 余裕」だけ太らせて塗る
   （太らせておけば、ロボットを「点」として扱える = コンフィギュレーション空間）
2. スタートからゴールまで A* で最短の道を探す（8 近傍、ヒューリスティックはオクタイル距離 = 斜め移動を含む最短距離）
3. 見通しの利く点を飛ばして（line of sight）、カクカクした格子の道を少ない折れ点の折れ線にする
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Iterable

import numpy as np

from ..common.geometry import Vec2

SQRT2 = math.sqrt(2.0)


class OccupancyGrid:
    def __init__(self, width: float, height: float, res: float = 0.02):
        self.w, self.h, self.res = width, height, res
        self.nx = max(1, int(math.ceil(width / res)))
        self.ny = max(1, int(math.ceil(height / res)))
        self.occ = np.zeros((self.ny, self.nx), dtype=bool)

    # ------------------------------------------------------------ 座標変換
    def cell(self, p: Vec2) -> tuple[int, int]:
        i = min(max(int(p.x / self.res), 0), self.nx - 1)
        j = min(max(int(p.y / self.res), 0), self.ny - 1)
        return i, j

    def center(self, i: int, j: int) -> Vec2:
        return Vec2((i + 0.5) * self.res, (j + 0.5) * self.res)

    def free(self, i: int, j: int) -> bool:
        return 0 <= i < self.nx and 0 <= j < self.ny and not self.occ[j, i]

    # ------------------------------------------------------------ 塗る
    def add_circle(self, c: Vec2, r: float) -> None:
        xs = (np.arange(self.nx) + 0.5) * self.res
        ys = (np.arange(self.ny) + 0.5) * self.res
        i0, i1 = np.searchsorted(xs, c.x - r), np.searchsorted(xs, c.x + r)
        j0, j1 = np.searchsorted(ys, c.y - r), np.searchsorted(ys, c.y + r)
        if i0 >= i1 or j0 >= j1:
            return
        gx, gy = np.meshgrid(xs[i0:i1], ys[j0:j1])
        self.occ[j0:j1, i0:i1] |= (gx - c.x) ** 2 + (gy - c.y) ** 2 <= r * r

    def add_walls(self, margin: float) -> None:
        k = int(math.ceil(margin / self.res))
        if k > 0:
            self.occ[:k, :] = True
            self.occ[-k:, :] = True
            self.occ[:, :k] = True
            self.occ[:, -k:] = True

    def nearest_free(self, i: int, j: int, max_r: int = 30) -> tuple[int, int] | None:
        """(i, j) が塞がっていれば、一番近い空きマスを探す（スタートが障害物に近すぎる時など）."""
        if self.free(i, j):
            return i, j
        for rad in range(1, max_r + 1):
            best = None
            for di in range(-rad, rad + 1):
                for dj in (-rad, rad) if abs(di) != rad else range(-rad, rad + 1):
                    if self.free(i + di, j + dj):
                        d = di * di + dj * dj
                        if best is None or d < best[0]:
                            best = (d, (i + di, j + dj))
            if best:
                return best[1]
        return None

    # ------------------------------------------------------------ 見通し
    def line_free(self, a: Vec2, b: Vec2) -> bool:
        d = (b - a).norm()
        n = max(1, int(d / (self.res * 0.5)))
        for k in range(n + 1):
            p = a + (b - a) * (k / n)
            if not self.free(*self.cell(p)):
                return False
        return True


def build_grid(width: float, height: float, obstacles: Iterable[tuple[Vec2, float]], robot_radius: float,
               margin: float = 0.03, res: float = 0.02) -> OccupancyGrid:
    """障害物 (中心, 半径) を robot_radius + margin だけ太らせた占有格子を作る."""
    g = OccupancyGrid(width, height, res)
    inflate = robot_radius + margin
    for c, r in obstacles:
        g.add_circle(c, r + inflate)
    g.add_walls(robot_radius)
    return g


def astar(grid: OccupancyGrid, start: Vec2, goal: Vec2) -> list[Vec2] | None:
    """A* で start → goal の格子経路（マスの中心の列）を返す. 見つからなければ None."""
    s = grid.nearest_free(*grid.cell(start))
    t = grid.nearest_free(*grid.cell(goal))
    if s is None or t is None:
        return None

    def h(c: tuple[int, int]) -> float:          # オクタイル距離（8 近傍での最短距離, 許容的）
        dx, dy = abs(c[0] - t[0]), abs(c[1] - t[1])
        return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)

    open_heap: list[tuple[float, float, tuple[int, int]]] = [(h(s), 0.0, s)]
    came: dict[tuple[int, int], tuple[int, int]] = {}
    cost = {s: 0.0}
    steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]
    while open_heap:
        _, g, c = heapq.heappop(open_heap)
        if c == t:
            path = [c]
            while c in came:
                c = came[c]
                path.append(c)
            return [grid.center(*q) for q in reversed(path)]
        if g > cost.get(c, math.inf):
            continue
        for di, dj, w in steps:
            n = (c[0] + di, c[1] + dj)
            if not grid.free(*n):
                continue
            if di and dj and not (grid.free(c[0] + di, c[1]) and grid.free(c[0], c[1] + dj)):
                continue          # 斜めに角をすり抜けない
            ng = g + w
            if ng < cost.get(n, math.inf):
                cost[n] = ng
                came[n] = c
                heapq.heappush(open_heap, (ng + h(n), ng, n))
    return None


def smooth_path(grid: OccupancyGrid, pts: list[Vec2]) -> list[Vec2]:
    """見通しの利く点まで飛ばして折れ点を減らす（string pulling の簡易版）."""
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not grid.line_free(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def plan_path(width: float, height: float, start: Vec2, goal: Vec2, obstacles: Iterable[tuple[Vec2, float]],
              robot_radius: float, margin: float = 0.03, res: float = 0.02) -> list[Vec2] | None:
    """start → goal の滑らかな折れ線経路. 先頭は start、末尾は goal（塞がっていれば最寄りの空き）."""
    grid = build_grid(width, height, list(obstacles), robot_radius, margin, res)
    cells = astar(grid, start, goal)
    if cells is None:
        return None
    cells[0] = start
    if grid.free(*grid.cell(goal)):
        cells[-1] = goal
    return smooth_path(grid, cells)


def path_length(pts: list[Vec2]) -> float:
    return sum((b - a).norm() for a, b in zip(pts, pts[1:], strict=False))
