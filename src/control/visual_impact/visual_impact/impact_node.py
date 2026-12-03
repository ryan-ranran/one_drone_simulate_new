import math
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from visual_impact.controller import ImpactController


class VisualImpactNode(Node):
    def __init__(self):
        super().__init__('visual_impact')
        defaults = dict(
            target_topic='/uav1/apriltag/front_target',
            imu_topic='/mavros/imu/data',
            odom_topic='/ego/odom',
            flight_state_topic='/flight_state',
            command_topic='/visual_impact/command',
            active_topic='/visual_impact/active',
            state_topic='/visual_impact/state',
            target_timeout=.3, imu_timeout=.3, odom_timeout=.5,
            impact_speed=.2, lateral_gain=.6, vertical_gain=.6,
            max_lateral_speed=.08, max_vertical_speed=.08,
            contact_distance=.18, camera_contact_hold=.1,
            require_imu_contact=True,
            imu_baseline_samples=20, impact_acceleration_delta=3.,
            impact_imu_hold=.05, blind_approach_timeout=1.,
            blind_approach_distance=.3,
            approach_timeout=8.,
            retreat_speed=.2, retreat_distance=.5, retreat_timeout=5.)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        for name in ('target_timeout', 'imu_timeout', 'odom_timeout'):
            if not math.isfinite(float(p(name))) or float(p(name)) <= 0:
                raise ValueError(name + ' must be positive and finite')
        sample_count = int(p('imu_baseline_samples'))
        if sample_count <= 0:
            raise ValueError('imu_baseline_samples must be positive')
        self.controller = ImpactController(*[
            p(name) for name in (
                'impact_speed', 'lateral_gain', 'vertical_gain',
                'max_lateral_speed', 'max_vertical_speed', 'contact_distance',
                'camera_contact_hold', 'require_imu_contact',
                'impact_acceleration_delta', 'impact_imu_hold',
                'blind_approach_timeout', 'blind_approach_distance',
                'approach_timeout', 'retreat_speed',
                'retreat_distance', 'retreat_timeout')])
        self.target = None
        self.target_at = self.imu_at = self.odom_at = -math.inf
        self.flight_state = 'IDLE'
        self.odom_position = None
        self.acceleration_samples = deque(maxlen=sample_count)
        self.acceleration_baseline = None
        self.acceleration_delta = 0.
        self.command_pub = self.create_publisher(
            TwistStamped, str(p('command_topic')), 1)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.active_pub = self.create_publisher(Bool, str(p('active_topic')), latched)
        self.state_pub = self.create_publisher(String, str(p('state_topic')), latched)
        self.active_pub.publish(Bool(data=False))
        self.state_pub.publish(String(data='IDLE'))
        self.create_subscription(PoseStamped, str(p('target_topic')),
                                 self.on_target, 1)
        self.create_subscription(
            Imu, str(p('imu_topic')), self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, str(p('odom_topic')), self.on_odom, 1)
        self.create_subscription(String, str(p('flight_state_topic')),
                                 self.on_flight_state, 1)
        self.create_service(Trigger, 'impact/start', self.start)
        self.create_timer(.05, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_target(self, msg):
        if msg.header.frame_id != 'base_link':
            return
        p = msg.pose.position
        values = (p.x, p.y, p.z)
        if all(math.isfinite(value) for value in values):
            self.target = values
            self.target_at = self.now()

    def on_imu(self, msg):
        a = msg.linear_acceleration
        magnitude = math.sqrt(a.x*a.x + a.y*a.y + a.z*a.z)
        if not math.isfinite(magnitude):
            return
        self.acceleration_samples.append(magnitude)
        if len(self.acceleration_samples) > 0:
            self.acceleration_baseline = (
                sum(self.acceleration_samples) / len(self.acceleration_samples))
            self.acceleration_delta = max(
                0., magnitude - self.acceleration_baseline)
        self.imu_at = self.now()

    def on_odom(self, msg):
        if msg.header.frame_id != 'odom':
            return
        p = msg.pose.pose.position
        values = (p.x, p.y, p.z)
        if all(math.isfinite(value) for value in values):
            self.odom_position = values
            self.odom_at = self.now()

    def on_flight_state(self, msg):
        self.flight_state = str(msg.data)

    def start(self, _request, response):
        if self.controller.state not in ('IDLE', 'DONE'):
            response.success = False
            response.message = 'Impact is already active'
            return response
        if self.flight_state != 'FRONT_ALIGNED_HOLD':
            response.success = False
            response.message = 'Impact requires FRONT_ALIGNED_HOLD'
            return response
        if (self.now() - self.target_at >
                float(self.get_parameter('target_timeout').value) or
                self.now() - self.odom_at >
                float(self.get_parameter('odom_timeout').value)):
            response.success = False
            response.message = 'Fresh tag and odometry required'
            return response
        if (self.controller.require_imu_contact and
                self.now() - self.imu_at >
                float(self.get_parameter('imu_timeout').value)):
            response.success = False
            response.message = 'Fresh IMU required for impact confirmation'
            return response
        response.success = self.controller.start(self.now())
        response.message = ('Impact started' if response.success
                            else 'Impact controller is unavailable')
        if response.success:
            self.active_pub.publish(Bool(data=True))
            self.state_pub.publish(String(data='APPROACH'))
        return response

    def step(self):
        target_fresh = (
            self.now() - self.target_at <=
            float(self.get_parameter('target_timeout').value))
        odom_fresh = (
            self.now() - self.odom_at <=
            float(self.get_parameter('odom_timeout').value))
        imu_fresh = (
            self.now() - self.imu_at <=
            float(self.get_parameter('imu_timeout').value))
        result = self.controller.step(
            self.now(), self.target, target_fresh, self.acceleration_delta,
            imu_fresh,
            self.odom_position, odom_fresh)
        if result.state == 'IDLE':
            return
        self.state_pub.publish(String(data=result.reason or result.state))
        if result.velocity is not None:
            command = TwistStamped()
            command.header.stamp = self.get_clock().now().to_msg()
            command.header.frame_id = 'base_link'
            command.twist.linear.x, command.twist.linear.y, command.twist.linear.z = (
                map(float, result.velocity))
            self.command_pub.publish(command)
        self.active_pub.publish(Bool(data=result.active))


def main(args=None):
    rclpy.init(args=args)
    node = VisualImpactNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
