import math
from dataclasses import dataclass


@dataclass
class ImpactDecision:
    state: str
    velocity: tuple[float, float, float] | None = None
    active: bool = False
    reason: str = ''


def clamp(value, limit):
    return max(-limit, min(limit, value))


class ImpactController:
    def __init__(self, impact_speed, lateral_gain, vertical_gain,
                 max_lateral_speed, max_vertical_speed, contact_distance,
                 camera_contact_hold,
                 require_imu_contact, impact_acceleration_delta,
                 impact_imu_hold, blind_approach_timeout,
                 blind_approach_distance,
                 approach_timeout, retreat_speed, retreat_distance,
                 retreat_timeout):
        values = (
            impact_speed, lateral_gain, vertical_gain, max_lateral_speed,
            max_vertical_speed, contact_distance, camera_contact_hold,
            impact_acceleration_delta, impact_imu_hold,
            blind_approach_timeout, blind_approach_distance,
            approach_timeout, retreat_speed, retreat_distance, retreat_timeout)
        if (not all(math.isfinite(float(value)) for value in values) or
                not all(float(value) > 0 for value in values)):
            raise ValueError('impact controller parameters must be positive and finite')
        self.impact_speed = float(impact_speed)
        self.lateral_gain = float(lateral_gain)
        self.vertical_gain = float(vertical_gain)
        self.max_lateral_speed = float(max_lateral_speed)
        self.max_vertical_speed = float(max_vertical_speed)
        self.contact_distance = float(contact_distance)
        self.camera_contact_hold = float(camera_contact_hold)
        self.require_imu_contact = bool(require_imu_contact)
        self.impact_acceleration_delta = float(impact_acceleration_delta)
        self.impact_imu_hold = float(impact_imu_hold)
        self.blind_approach_timeout = float(blind_approach_timeout)
        self.blind_approach_distance = float(blind_approach_distance)
        self.approach_timeout = float(approach_timeout)
        self.retreat_speed = float(retreat_speed)
        self.retreat_distance = float(retreat_distance)
        self.retreat_timeout = float(retreat_timeout)
        self.state = 'IDLE'
        self.started_at = None
        self.contact_since = None
        self.imu_impact_since = None
        self.blind_started_at = None
        self.blind_origin = None
        self.retreat_started_at = None
        self.retreat_origin = None

    def start(self, now):
        if self.state not in ('IDLE', 'DONE'):
            return False
        self.state = 'APPROACH'
        self.started_at = float(now)
        self.contact_since = None
        self.imu_impact_since = None
        self.blind_started_at = None
        self.blind_origin = None
        self.retreat_started_at = None
        self.retreat_origin = None
        return True

    def step(self, now, tag_position, tag_fresh, acceleration_delta,
             imu_fresh, odom_position, odom_fresh):
        now = float(now)
        if self.state == 'IDLE':
            return ImpactDecision('IDLE')
        if self.state == 'DONE':
            return ImpactDecision('DONE', reason='IMPACT_DONE')
        if self.state == 'APPROACH':
            if now - self.started_at >= self.approach_timeout:
                self.state = 'DONE'
                return ImpactDecision('DONE', velocity=(0., 0., 0.),
                                      active=False, reason='APPROACH_TIMEOUT')
            if self.require_imu_contact and not imu_fresh:
                return ImpactDecision(
                    'APPROACH_HOLD', active=True, reason='WAITING_FOR_IMU')
            if acceleration_delta >= self.impact_acceleration_delta:
                if self.imu_impact_since is None:
                    self.imu_impact_since = now
            else:
                self.imu_impact_since = None
            if not tag_fresh or tag_position is None:
                camera_contact = (
                    self.contact_since is not None and
                    now - self.contact_since >= self.camera_contact_hold)
                if camera_contact:
                    self.state = 'APPROACH_BLIND'
                    self.blind_started_at = now
                    self.blind_origin = (tuple(odom_position)
                                         if odom_position is not None else None)
                    return self.blind_step(
                        now, acceleration_delta, odom_position, odom_fresh)
                return ImpactDecision(
                    'APPROACH_HOLD', active=True, reason='WAITING_FOR_TAG')
            x, y, z = tag_position
            if x <= self.contact_distance:
                if self.contact_since is None:
                    self.contact_since = now
            else:
                self.contact_since = None
            camera_contact = (
                self.contact_since is not None and
                now - self.contact_since >= self.camera_contact_hold)
            imu_contact = (
                self.imu_impact_since is not None and
                now - self.imu_impact_since >= self.impact_imu_hold)
            if camera_contact and (not self.require_imu_contact or imu_contact):
                return self.begin_retreat(now, odom_position, 'CONTACT_CONFIRMED')
            velocity = (
                self.impact_speed,
                clamp(self.lateral_gain * y, self.max_lateral_speed),
                clamp(self.vertical_gain * z, self.max_vertical_speed))
            return ImpactDecision('APPROACH', velocity=velocity, active=True)
        if self.state == 'APPROACH_BLIND':
            if now - self.blind_started_at >= self.blind_approach_timeout:
                self.state = 'DONE'
                return ImpactDecision('DONE', velocity=(0., 0., 0.),
                                      active=False, reason='BLIND_APPROACH_TIMEOUT')
            if not odom_fresh or odom_position is None or self.blind_origin is None:
                return ImpactDecision(
                    'APPROACH_BLIND_HOLD', active=True,
                    reason='WAITING_FOR_ODOMETRY')
            if (math.dist(self.blind_origin, odom_position) >=
                    self.blind_approach_distance):
                self.state = 'DONE'
                return ImpactDecision('DONE', velocity=(0., 0., 0.),
                                      active=False,
                                      reason='BLIND_APPROACH_DISTANCE_LIMIT')
            if acceleration_delta >= self.impact_acceleration_delta:
                if self.imu_impact_since is None:
                    self.imu_impact_since = now
            else:
                self.imu_impact_since = None
            imu_contact = (
                self.imu_impact_since is not None and
                now - self.imu_impact_since >= self.impact_imu_hold)
            if imu_contact or not self.require_imu_contact:
                return self.begin_retreat(
                    now, odom_position, 'BLIND_CONTACT_CONFIRMED')
            return ImpactDecision('APPROACH_BLIND',
                                  velocity=(self.impact_speed, 0., 0.),
                                  active=True, reason='BLIND_APPROACH')
        if self.state == 'RETREAT':
            if not odom_fresh or odom_position is None:
                return ImpactDecision(
                    'RETREAT_HOLD', active=True, reason='WAITING_FOR_ODOMETRY')
            distance = math.dist(self.retreat_origin, odom_position)
            if distance >= self.retreat_distance:
                self.state = 'DONE'
                return ImpactDecision('DONE', velocity=(0., 0., 0.),
                                      active=False, reason='RETREAT_COMPLETE')
            if now - self.retreat_started_at >= self.retreat_timeout:
                self.state = 'DONE'
                return ImpactDecision('DONE', velocity=(0., 0., 0.),
                                      active=False, reason='RETREAT_TIMEOUT')
            return ImpactDecision('RETREAT', velocity=(-self.retreat_speed, 0., 0.),
                                  active=True)
        raise RuntimeError(f'unknown impact controller state: {self.state}')

    def blind_step(self, now, acceleration_delta, odom_position, odom_fresh):
        if not odom_fresh or odom_position is None or self.blind_origin is None:
            return ImpactDecision(
                'APPROACH_BLIND_HOLD', active=True,
                reason='WAITING_FOR_ODOMETRY')
        if acceleration_delta >= self.impact_acceleration_delta:
            self.imu_impact_since = now
        return ImpactDecision('APPROACH_BLIND',
                              velocity=(self.impact_speed, 0., 0.),
                              active=True, reason='BLIND_APPROACH')

    def begin_retreat(self, now, odom_position, reason):
        if odom_position is None:
            return ImpactDecision(
                'APPROACH_HOLD', active=True, reason='WAITING_FOR_ODOMETRY')
        self.state = 'RETREAT'
        self.retreat_started_at = now
        self.retreat_origin = tuple(odom_position)
        return ImpactDecision('RETREAT', velocity=(-self.retreat_speed, 0., 0.),
                              active=True, reason=reason)
