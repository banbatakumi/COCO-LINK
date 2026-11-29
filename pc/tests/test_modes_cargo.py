import math

from coco_link.common.geometry import Pose2D, Vec2
from coco_link.modes.cargo_transport import CargoTransportMode, pushing_slots
from coco_link.sim.engine import SimConfig, SimEngine

from .helpers import run_closed_loop


def test_pushing_slots_are_behind_and_apart():
    slots = pushing_slots(Vec2(1, 1), 0.05, Vec2(2, 1), 3, 0.06, 0.03, 70)
    for s in slots:
        assert s.x < 1.0 and s.th == 0.0          # 物資の後ろ（目的地と反対側）で、目的地を向く
    for a, b in zip(slots, slots[1:], strict=False):
        assert a.distance_to(b) >= 0.12           # 隣どうし重ならない


def run_transport(robots, cargo_xy, goal_xy, seconds):
    e = SimEngine(SimConfig(seed=11, param_spread=0.05))
    for i, pose in enumerate(robots):
        e.add_robot(i + 1, pose)
    cargo = e.add_body("cargo", *cargo_xy, 0.06)
    mode = CargoTransportMode(CargoTransportMode.Params(goal_x=goal_xy[0], goal_y=goal_xy[1], pushers=3))
    run_closed_loop(e, mode, seconds)
    return e, cargo, mode


def test_cargo_is_pushed_to_goal():
    e, cargo, mode = run_transport([Pose2D(0.4, 0.7, 0.0), Pose2D(0.4, 1.0, 0.0), Pose2D(0.4, 1.3, 0.0)],
                                   (1.1, 1.0), (2.3, 1.2), 60.0)
    assert math.hypot(cargo.x - 2.3, cargo.y - 1.2) < 0.1, (cargo.x, cargo.y, mode.status)
    assert "運びました" in mode.status


def test_robots_go_around_cargo_when_starting_in_front():
    """目的地側にいるロボットは物資を逆に押さずに回り込む."""
    e, cargo, mode = run_transport([Pose2D(1.8, 0.8, math.pi), Pose2D(1.8, 1.2, math.pi), Pose2D(0.5, 1.0, 0.0)],
                                   (1.2, 1.0), (2.4, 1.0), 70.0)
    assert math.hypot(cargo.x - 2.4, cargo.y - 1.0) < 0.1, (cargo.x, cargo.y, mode.status)
