import pytest

from coco_link.common.geometry import Pose2D
from coco_link.modes.choreography import (
    ChoreographyMode,
    available_files,
    choreo_dir,
    load_choreography,
    parse_choreography,
)
from coco_link.sim.engine import SimConfig, SimEngine

from .helpers import apply_commands, run_closed_loop, world_from_engine


def test_bundled_choreographies_are_valid():
    assert "demo.yaml" in available_files()
    for name in available_files():
        ch = load_choreography(choreo_dir() / name)
        assert ch.steps and ch.duration > 0


def test_parse_errors_point_to_step():
    with pytest.raises(ValueError, match=r"steps\[1\]"):
        parse_choreography({"steps": [{"t": 0, "shape": "line"}, {"t": 1, "shape": "star"}]})
    with pytest.raises(ValueError, match="知らない項目"):
        parse_choreography({"steps": [{"t": 0, "colour": 1}]})


def test_bpm_converts_beats_to_seconds():
    ch = parse_choreography({"bpm": 120, "steps": [{"t": 0}, {"t": 8}]})
    assert ch.steps[1].t == pytest.approx(4.0)


def test_timeline_switches_shape_led_and_buzzer():
    ch = parse_choreography({"loop": False, "steps": [
        {"t": 0, "shape": "line", "spacing": 0.3, "center": [1.5, 1.0], "heading": 90, "led": [1, 2, 3, "solid"]},
        {"t": 15, "shape": "column", "buzzer": "ok", "led": [4, 5, 6, "blink"]},
        {"t": 60}]})
    e = SimEngine(SimConfig(seed=2, param_spread=0.05))
    for i, x in enumerate([0.6, 1.2, 1.8, 2.4]):
        e.add_robot(i + 1, Pose2D(x, 0.6, 0.0))
    mode = ChoreographyMode(choreography=ch)
    run_closed_loop(e, mode, 14.0)
    assert mode.formation.params.shape == "line" and mode.led == (1, 2, 3, "solid")
    w = world_from_engine(e)
    mode.t = 14.99
    cmds = mode.step(w, 0.05)
    buzz = {c.buzzer for c in cmds.values()}
    apply_commands(e, w, cmds)
    assert buzz == {"ok"} and mode.formation.params.shape == "column"
    run_closed_loop(e, mode, 25.0)
    ys = [e.robots[i].pose.y for i in range(1, 5)]
    assert max(ys) - min(ys) > 0.8          # 縦一列になった
    assert all(c.led == (4, 5, 6, "blink") for c in mode.step(world_from_engine(e), 0.05).values())
