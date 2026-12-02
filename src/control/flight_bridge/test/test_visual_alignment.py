import importlib.util
import math
from pathlib import Path

import pytest

module_path = Path(__file__).parents[1] / 'src' / 'visual_alignment.py'
spec = importlib.util.spec_from_file_location('visual_alignment', module_path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
alignment_ready = module.alignment_ready
alignment_velocity = module.alignment_velocity
front_alignment_ready = module.front_alignment_ready
front_alignment_velocity = module.front_alignment_velocity


def test_velocity_is_gain_limited_and_points_toward_tag():
    assert alignment_velocity(.1, -.2, .6, .15) == pytest.approx((.06, -.12))


def test_velocity_magnitude_is_capped():
    x, y = alignment_velocity(2., 2., 1., .15)
    assert math.hypot(x, y) == pytest.approx(.15)
    assert x == pytest.approx(y)


def test_alignment_requires_position_and_speed_tolerance():
    assert alignment_ready(.03, .04, .02, .06, .05)
    assert not alignment_ready(.05, .05, .02, .06, .05)
    assert not alignment_ready(.01, .0, .1, .06, .05)


def test_front_velocity_corrects_all_three_body_axes():
    velocity = front_alignment_velocity(.2, -.1, .05, (.5, .8, 1.0), .5)
    assert velocity == pytest.approx((.1, -.08, .05))


def test_front_velocity_limits_total_3d_speed():
    velocity = front_alignment_velocity(2., 2., 2., (1., 1., 1.), .15)
    assert math.sqrt(sum(axis*axis for axis in velocity)) == pytest.approx(.15)


def test_front_alignment_uses_total_position_and_speed_error():
    assert front_alignment_ready(.04, .03, .02, .04, .06, .05)
    assert not front_alignment_ready(.04, .04, .03, .04, .06, .05)
    assert not front_alignment_ready(.01, .01, .01, .06, .06, .05)
