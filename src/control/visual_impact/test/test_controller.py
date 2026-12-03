import importlib.util
from pathlib import Path

module_path = Path(__file__).parents[1] / 'visual_impact' / 'controller.py'
spec = importlib.util.spec_from_file_location('impact_controller', module_path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
ImpactController = module.ImpactController


def controller(require_imu=True):
    return ImpactController(
        impact_speed=.2,
        lateral_gain=.5,
        vertical_gain=.5,
        max_lateral_speed=.08,
        max_vertical_speed=.08,
        contact_distance=.2,
        camera_contact_hold=.1,
        require_imu_contact=require_imu,
        impact_acceleration_delta=3.,
        impact_imu_hold=.05,
        blind_approach_timeout=1.,
        blind_approach_distance=.3,
        approach_timeout=8.,
        retreat_speed=.2,
        retreat_distance=.5,
        retreat_timeout=5.)


def test_approach_tracks_tag_laterally():
    c = controller()
    assert c.start(0.)
    result = c.step(0.1, (1.5, .1, -.1), True, 0., True,
                    (0., 0., 0.), True)
    assert result.state == 'APPROACH'
    assert result.velocity == (.2, .05, -.05)


def test_contact_requires_close_camera_and_imu_dwell():
    c = controller()
    c.start(0.)
    c.step(0.01, (.19, 0., 0.), True, 3.5, True, (0., 0., 0.), True)
    assert c.step(.12, (.19, 0., 0.), True, 3.5, True,
                  (0., 0., 0.), True).state == 'RETREAT'


def test_camera_only_mode_confirms_close_tag():
    c = controller(require_imu=False)
    c.start(0.)
    c.step(0.01, (.19, 0., 0.), True, 0., False, (0., 0., 0.), True)
    assert c.step(.12, (.19, 0., 0.), True, 0., False,
                  (0., 0., 0.), True).state == 'RETREAT'


def test_tag_loss_before_camera_dwell_does_not_confirm_contact():
    c = controller()
    c.start(0.)
    c.step(.01, (.19, 0., 0.), True, 0., True, (0., 0., 0.), True)
    result = c.step(.05, None, False, 0., True, (0., 0., 0.), True)
    assert result.state == 'APPROACH_HOLD'


def test_approach_timeout_never_retreats_without_confirmed_contact():
    c = controller()
    c.start(0.)
    result = c.step(9., (1.5, 0., 0.), True, 0., True,
                    (0., 0., 0.), True)
    assert result.state == 'DONE'
    assert result.reason == 'APPROACH_TIMEOUT'
    assert not result.active
    assert result.velocity == (0., 0., 0.)


def test_retreat_is_one_shot_and_ends_after_distance():
    c = controller()
    c.start(0.)
    c.step(.01, (.19, 0., 0.), True, 3.5, True, (0., 0., 0.), True)
    result = c.step(.12, (.19, 0., 0.), True, 3.5, True,
                    (0., 0., 0.), True)
    assert result.state == 'RETREAT'
    assert result.velocity == (-.2, 0., 0.)
    result = c.step(.2, None, False, 0., True, (.4, 0., 0.), True)
    assert result.state == 'RETREAT'
    result = c.step(.4, None, False, 0., True, (.51, 0., 0.), True)
    assert result.state == 'DONE'
    assert not result.active
    assert c.start(1.)


def test_close_tag_loss_continues_blind_until_imu_impact():
    c = controller()
    c.start(0.)
    c.step(.01, (.19, 0., 0.), True, 0., True, (0., 0., 0.), True)
    blind = c.step(.12, None, False, 0., True, (0., 0., 0.), True)
    assert blind.state == 'APPROACH_BLIND'
    assert blind.velocity == (.2, 0., 0.)
    c.step(.13, None, False, 3.5, True, (.02, 0., 0.), True)
    impact = c.step(.19, None, False, 3.5, True, (.04, 0., 0.), True)
    assert impact.state == 'RETREAT'
