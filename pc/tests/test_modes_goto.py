import math

from coco_link.common.geometry import Pose2D, Vec2
from coco_link.control.path_planning import build_grid, path_length, plan_path
from coco_link.modes.goto import GotoMode
from coco_link.sim.engine import SimConfig, SimEngine

from .helpers import run_closed_loop


def test_astar_goes_around_obstacle():
    obs = [(Vec2(1.5, 1.0), 0.3)]
    path = plan_path(3.0, 2.0, Vec2(0.5, 1.0), Vec2(2.5, 1.0), obs, robot_radius=0.06)
    assert path is not None and path[0] == Vec2(0.5, 1.0) and path[-1] == Vec2(2.5, 1.0)
    grid = build_grid(3.0, 2.0, obs, 0.06)
    for a, b in zip(path, path[1:], strict=False):
        assert grid.line_free(a, b) or a == path[0]
    assert 2.0 < path_length(path) < 2.6           # 直線 2.0 m より長いが、大回りしすぎない
    assert len(path) <= 6                          # 平滑化で折れ点が少ない


def test_astar_no_path():
    wall = [(Vec2(1.5, y / 10), 0.1) for y in range(0, 21)]      # 縦に塞ぐ
    assert plan_path(3.0, 2.0, Vec2(0.5, 1.0), Vec2(2.5, 1.0), wall, 0.06) is None


def test_goto_mode_avoids_obstacle_and_arrives():
    e = SimEngine(SimConfig(seed=7, param_spread=0.05))
    e.add_robot(1, Pose2D(0.4, 1.0, 0.0))
    e.add_robot(2, Pose2D(0.4, 0.6, 0.0))
    obs = e.add_body("obstacle", 1.4, 0.9, 0.25)
    mode = GotoMode(GotoMode.Params(goal_x=2.4, goal_y=0.9))
    min_clear = [math.inf]

    def watch(engine, t):
        for r in engine.robots.values():
            d = math.hypot(r.pose.x - obs.x, r.pose.y - obs.y) - obs.r - r.params.body_radius
            min_clear[0] = min(min_clear[0], d)

    run_closed_loop(e, mode, 30.0, on_step=watch)
    assert "2/2 台到着" in mode.status, mode.status
    assert min_clear[0] > 0.0          # 一度も障害物に触れていない
