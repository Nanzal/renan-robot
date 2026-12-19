"""
Run with: python -m robotpy test

These also run automatically before every deploy.
"""

import json
import math
from pathlib import Path

import ntcore
import pytest

# Runs the whole robot through autonomous, teleop and a practice match, and fails
# if anything crashes
from pyfrc.tests import *  # noqa: F401,F403
from wpimath.geometry import Translation2d

import constants as c
from commands.drive_commands import shape_sticks
from subsystems.drivetrain import limit_change

LAYOUT = Path(__file__).parent.parent / "deploy" / "elastic-layout.json"


def layout_widgets():
    for tab in json.loads(LAYOUT.read_text())["tabs"]:
        for widget in tab["grid_layout"]["containers"]:
            yield f'{tab["name"]}/{widget["title"]}', widget["properties"]["topic"]


def test_every_elastic_widget_has_data(control):
    """Catches a name that was changed in the code but not in the layout."""
    with control.run_robot():
        control.step_timing(seconds=1.0, autonomous=False, enabled=False)
        topics = [
            t.getName() for t in ntcore.NetworkTableInstance.getDefault().getTopics()
        ]
        missing = [
            title
            for title, wanted in layout_widgets()
            if not any(t == wanted or t.startswith(wanted + "/") for t in topics)
        ]
    assert missing == []


def test_wheel_offsets_match_constants(control, robot):
    """
    The simulated wheels start out pointing straight ahead, so the Setup tab should
    suggest exactly the offsets that are already in constants.py.
    """
    with control.run_robot():
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        suggested = robot.container.drivetrain.suggested_steer_offsets_deg()
    expected = [
        c.FRONT_LEFT_STEER_OFFSET,
        c.FRONT_RIGHT_STEER_OFFSET,
        c.BACK_LEFT_STEER_OFFSET,
        c.BACK_RIGHT_STEER_OFFSET,
    ]
    for got, want in zip(suggested, expected):
        difference = math.remainder(got - math.degrees(want), 360)
        assert difference == pytest.approx(0, abs=0.5)


def test_acceleration_limit():
    stopped, fast = Translation2d(0, 0), Translation2d(3, 4)
    step = limit_change(stopped, fast, 0.5)
    assert step.norm() == pytest.approx(0.5)  # no bigger than allowed...
    assert step.y / step.x == pytest.approx(4 / 3)  # ...and in the right direction
    assert limit_change(fast, stopped, 0.5).norm() == pytest.approx(4.5)  # braking
    assert limit_change(stopped, step, 0.6) == step  # arrives exactly


def test_sticks():
    assert shape_sticks(0.05, 0.05) == (0.0, 0.0)  # inside the deadband
    assert shape_sticks(1.0, 0.0) == pytest.approx((1.0, 0.0))
    assert math.hypot(*shape_sticks(1.0, 1.0)) == pytest.approx(1.0)  # diagonal
    assert shape_sticks(-0.5, 0.0)[0] < 0  # direction is kept
