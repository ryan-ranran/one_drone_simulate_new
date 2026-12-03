"""Manual OFFBOARD control contracts; all PX4 output is mocked."""
from unittest.mock import Mock

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from flight_bridge.mavros_adapter import LocalPosition as VehicleLocalPosition
from mavros_msgs.msg import State
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger

from flight_bridge.flight_bridge import FlightBridge


@pytest.fixture
def bridge(monkeypatch):
    monkeypatch.setattr('flight_bridge.flight_bridge.MavrosAdapter', Mock())
    rclpy.init()
    n = FlightBridge()
    n.now = lambda: 100.
    n.on_position(VehicleLocalPosition(
        x=1., y=2., z=-1.5, heading=0.))
    n.on_status(State(connected=True, armed=True, mode='OFFBOARD'))
    odom = Odometry()
    odom.header.frame_id = 'odom'
    odom.header.stamp.sec = 100
    odom.pose.pose.orientation.w = 1.
    n.on_ego_odom(odom)
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


def command(stamp=100., speed=.3):
    msg = PositionCommand()
    msg.header.frame_id = 'odom'
    ns = round(stamp * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
    msg.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
    msg.velocity.x = speed
    return msg


def test_manual_offboard_latches_airborne_position_without_takeoff(bridge):
    n = bridge
    n.tick()
    assert n.state == 'HOLD'
    n.px4_adapter.position.assert_called_with((1., 2., -1.5), 0.)
    n.position.x = 1.1
    n.position.z = -1.4
    n.tick()
    n.px4_adapter.position.assert_called_with((1., 2., -1.5), 0.)
    n.px4_adapter.arm.assert_not_called()
    n.px4_adapter.set_mode.assert_not_called()
    assert n.takeoff_target is None
    assert not n.takeoff(Trigger.Request(), Trigger.Response()).success


def test_fresh_ego_runs_without_health_map_depth_or_resume_service(bridge):
    n = bridge
    n.on_position_command(command())
    n.tick()
    assert n.state == 'CRUISE'
    assert n.px4_adapter.velocity_body.call_args.args[0] == pytest.approx((.3, 0., 0.))
    n.px4_adapter.arm.assert_not_called()
    n.px4_adapter.set_mode.assert_not_called()


def test_front_alignment_replaces_ego_with_tag_body_velocity(bridge):
    n = bridge
    n.tick()
    n.on_position_command(command())
    target = PoseStamped()
    target.header.frame_id = 'base_link'
    target.header.stamp.sec = 100
    target.pose.position.x = 1.7
    target.pose.position.y = .1
    target.pose.position.z = -.05
    n.on_front_visual_alignment(target)

    response = n.front_align(Trigger.Request(), Trigger.Response())
    assert response.success
    assert n.state == 'FRONT_ALIGNING'
    n.tick()

    assert n.px4_adapter.velocity_body.call_args.args[0] == pytest.approx((.1, .08, -.04))
    assert n.cmd is None
    assert n.yaw_mode == 'FRONT_VISUAL_ALIGNMENT'
    assert not n.navigation_ready


def test_front_alignment_holds_when_tag_is_lost(bridge):
    n = bridge
    n.tick()
    assert n.front_align(Trigger.Request(), Trigger.Response()).success
    n.now = lambda: 100.6
    n.pose_at = n.status_at = n.ego_odom_at = 100.6
    n.tick()
    assert n.state == 'FRONT_VISUAL_HOLD'
    assert n.hold_reason == 'WAITING_FOR_FRONT_VISUAL_ALIGNMENT'
    n.on_position_command(command(100.6))
    assert n.cmd is None
    n.px4_adapter.position.assert_called_with((1., 2., -1.5), 0.)


def test_front_alignment_finishes_after_stable_target(bridge):
    n = bridge
    n.tick()
    assert n.front_align(Trigger.Request(), Trigger.Response()).success
    target = PoseStamped()
    target.header.frame_id = 'base_link'
    target.header.stamp.sec = 100
    target.pose.position.x = float(n.p('front_visual_alignment_distance'))
    n.on_front_visual_alignment(target)
    n.tick()
    assert n.state == 'FRONT_ALIGNING'

    n.now = lambda: 101.1
    n.pose_at = n.status_at = n.ego_odom_at = 101.1
    n.ego_odom.header.stamp.sec = 101
    n.ego_odom.header.stamp.nanosec = 100000000
    target.header.stamp.sec, target.header.stamp.nanosec = 101, 100000000
    n.on_front_visual_alignment(target)
    n.tick()
    assert n.state == 'FRONT_ALIGNED_HOLD'
    assert n.hold_reason == 'FRONT_VISUAL_ALIGNMENT_COMPLETE'


def test_front_aligned_hold_rejects_ego_until_explicit_resume(bridge):
    n = bridge
    n.state = 'FRONT_ALIGNED_HOLD'
    n.hold_target = (1., 2., -1.5)
    n.on_position_command(command(100.))
    n.tick()

    assert n.state == 'FRONT_ALIGNED_HOLD'
    n.px4_adapter.velocity_body.assert_not_called()
    n.px4_adapter.position.assert_called_with((1., 2., -1.5), 0.)

    response = n.resume_navigation(Trigger.Request(), Trigger.Response())
    assert response.success
    assert n.state == 'HOLD'
    n.now = lambda: 100.1
    n.pose_at = n.status_at = n.ego_odom_at = 100.1
    n.on_position_command(command(100.1, speed=.2))
    n.tick()
    assert n.state == 'CRUISE'
    assert n.px4_adapter.velocity_body.call_args.args[0] == pytest.approx((.2, 0., 0.))


def test_front_visual_hold_rejects_ego_until_explicit_resume(bridge):
    n = bridge
    n.state = 'FRONT_VISUAL_HOLD'
    n.hold_reason = 'WAITING_FOR_FRONT_VISUAL_ALIGNMENT'
    n.hold_target = (1., 2., -1.5)
    n.on_position_command(command(100.))
    n.tick()

    assert n.state == 'FRONT_VISUAL_HOLD'
    assert n.cmd is None
    n.px4_adapter.velocity_body.assert_not_called()

    response = n.resume_navigation(Trigger.Request(), Trigger.Response())
    assert response.success
    assert n.state == 'HOLD'


def test_front_visual_hold_resumes_alignment_when_tag_returns(bridge):
    n = bridge
    n.state = 'FRONT_VISUAL_HOLD'
    n.hold_target = (1., 2., -1.5)
    n.front_visual_alignment_started = n.now()
    target = PoseStamped()
    target.header.frame_id = 'base_link'
    target.header.stamp.sec = 100
    target.pose.position.x = 1.8
    n.front_visual_alignment_target = target
    n.front_visual_alignment_at = n.now()
    n.tick()

    assert n.state == 'FRONT_ALIGNING'
    assert n.px4_adapter.velocity_body.call_args.args[0] == pytest.approx((.15, 0., 0.))
    n.px4_adapter.position.assert_not_called()


def test_visual_impact_owns_control_then_returns_to_aligned_hold(bridge):
    n = bridge
    n.state = 'FRONT_ALIGNED_HOLD'
    n.hold_target = (1., 2., -1.5)
    n.on_impact_active(type('ImpactActive', (), {'data': True})())
    assert n.state == 'IMPACT'

    command = TwistStamped()
    command.header.frame_id = 'base_link'
    command.header.stamp.sec = 100
    command.twist.linear.x = .2
    n.on_impact_command(command)
    n.tick()
    assert n.px4_adapter.velocity_body.call_args.args[0] == pytest.approx(
        (.2, 0., 0.))

    n.on_impact_active(type('ImpactActive', (), {'data': False})())
    assert n.state == 'FRONT_ALIGNED_HOLD'
    assert n.hold_reason == 'VISUAL_IMPACT_COMPLETE'


def test_command_loss_latches_stop_then_fresh_command_resumes(bridge):
    n = bridge
    n.on_position_command(command())
    n.tick()
    n.now = lambda: 100.3
    n.pose_at = n.status_at = 100.3
    n.position.x = 1.5
    n.tick()
    assert n.state == 'HOLD'
    n.px4_adapter.position.assert_called_with((1.5, 2., -1.5), 0.)
    n.on_ego_odom(n.ego_odom)
    n.ego_odom.header.stamp.nanosec = 300000000
    n.on_position_command(command(100.3))
    n.tick()
    assert n.state == 'CRUISE'


def test_mode_exit_releases_tracking_and_reentry_latches_current_position(bridge):
    n = bridge
    n.on_position_command(command())
    n.tick()
    n.px4_adapter.velocity_body.reset_mock()
    n.on_status(State(connected=True, armed=True, mode='POSCTL'))
    n.tick()
    assert n.state == 'IDLE' and n.cmd is None
    n.px4_adapter.velocity_body.assert_not_called()
    n.px4_adapter.arm.assert_not_called()
    n.px4_adapter.set_mode.assert_not_called()
    n.position.x = 5.
    n.on_status(State(connected=True, armed=True, mode='OFFBOARD'))
    n.tick()
    n.px4_adapter.position.assert_called_with((5., 2., -1.5), 0.)
    assert n.state == 'HOLD'


def test_standby_stream_does_not_arm_or_change_mode(bridge):
    n = bridge
    n.on_status(State(connected=True, armed=False, mode='POSCTL'))
    n.tick()
    assert n.state == 'IDLE'
    n.px4_adapter.position.assert_called_with((1., 2., -1.5), 0.)
    n.px4_adapter.arm.assert_not_called()
    n.px4_adapter.set_mode.assert_not_called()


def test_rc_can_reenter_offboard_after_a_landing_request(bridge):
    n = bridge
    n.tick()
    assert n.land(Trigger.Request(), Trigger.Response()).success
    n.on_status(State(connected=True, armed=True, mode='AUTO.LAND'))
    n.tick()
    n.on_status(State(connected=True, armed=True, mode='OFFBOARD'))
    n.tick()
    assert n.state == 'HOLD'
    n.now = lambda: 100.1
    n.on_position_command(command(100.1))
    n.tick()
    assert n.state == 'CRUISE'


@pytest.mark.parametrize('bad', ['command_nan', 'odom_nan', 'odom_old', 'quaternion_zero', 'position_stale'])
def test_unusable_inputs_fall_back_to_hold(bridge, bad):
    n = bridge
    msg = command()
    if bad == 'command_nan':
        msg.velocity.x = float('nan')
    elif bad == 'odom_nan':
        n.ego_odom.pose.pose.position.x = float('nan')
    elif bad == 'odom_old':
        n.ego_odom.header.stamp.sec = 90
    elif bad == 'quaternion_zero':
        n.ego_odom.pose.pose.orientation.w = 0.
    else:
        n.pose_at = 90.
    n.on_position_command(msg)
    n.tick()
    assert n.state == 'HOLD'
    n.px4_adapter.velocity_body.assert_not_called()
    if bad == 'position_stale':
        n.px4_adapter.velocity_ned.assert_called_with((0., 0., 0.))


def test_status_loss_does_not_keep_following_ego(bridge):
    n = bridge
    n.on_position_command(command())
    n.tick()
    n.status_at = 90.
    n.px4_adapter.velocity_body.reset_mock()
    n.tick()
    assert n.state == 'HOLD'
    n.position.x = 1.5
    n.tick()
    n.px4_adapter.position.assert_called_with((1., 2., -1.5), 0.)
    n.px4_adapter.velocity_body.assert_not_called()


def test_reset_discards_old_data_without_requiring_map_ack(bridge):
    n = bridge
    n.on_position_command(command())
    n.tick()
    n.on_vio_reset(Header(stamp=n.get_clock().now().to_msg(), frame_id='reset'))
    assert n.cmd is None and n.ego_odom is None
    # Use the same time base as the deterministic samples.
    n.reset_sensor_stamp = 100.
    n.now = lambda: 100.1
    n.pose_at = n.status_at = 100.1
    n.tick()
    assert n.state == 'HOLD'
    odom = Odometry()
    odom.header.frame_id = 'odom'
    odom.header.stamp.sec, odom.header.stamp.nanosec = 100, 100000000
    odom.pose.pose.orientation.w = 1.
    n.on_ego_odom(odom)
    n.on_position_command(command(100.1))
    n.tick()
    assert n.state == 'CRUISE'
