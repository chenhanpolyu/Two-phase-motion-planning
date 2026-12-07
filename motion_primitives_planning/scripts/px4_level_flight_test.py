#!/usr/bin/env python3
"""Measure steady airspeed or step responses in the empty PX4 Plane SITL world."""

import math
import sys
from collections import deque
from pathlib import Path

import rospy
from geometry_msgs.msg import Vector3, Vector3Stamped
from std_msgs.msg import Header
from tf.transformations import euler_from_quaternion

sys.path.insert(0, str(Path(__file__).resolve().parent))
from px4_offboard_bridge import Px4OffboardBridge, clamp


class StableAirspeed:
    duration = 10.0

    def __init__(self):
        self.samples = deque()

    def add(self, stamp, airspeed, height, level):
        samples = self.samples
        if not level:
            samples.clear()
            return None
        if samples and (stamp <= samples[-1][0] or stamp - samples[-1][0] > 1.5):
            samples.clear()
        samples.append((stamp, airspeed, height))
        while len(samples) > 1 and samples[1][0] <= stamp - self.duration:
            samples.popleft()
        if stamp - samples[0][0] < self.duration:
            return None
        speeds = [speed for _, speed, _ in samples]
        heights = [altitude for _, _, altitude in samples]
        low, high = min(speeds), max(speeds)
        if high - low <= 0.65 and max(heights) - min(heights) <= 1.0:
            return sum(speeds) / len(speeds), low, high
        return None


class LevelFlightTest(Px4OffboardBridge):
    altitude = 60.0

    def __init__(self):
        super().__init__()
        self.heading = None
        self.started = None
        self.level_since = None
        self.measuring = False
        self.completed = False
        self.last_hud_stamp = None
        self.last_reference_time = None
        self.height_integral = 0.0
        self.airspeed = StableAirspeed()

    def update(self, now, dt):
        if self.started is None:
            self.started = now
        super().update(now, dt)
        if not self.completed and (self.takeover.failed or now - self.started >= 110.0):
            rospy.logerr('Full-throttle level-flight test ended without a stable airspeed measurement')
            rospy.signal_shutdown('No valid measurement')

    def flight_reference(self, samples, sample_time, position, quaternion, velocity):
        return self.level_reference(sample_time, position, quaternion, velocity, self.measuring)

    def level_reference(self, sample_time, position, quaternion, velocity, integrate_height, descent=6):
        if velocity is None or self.offset is None:
            return None
        height = position.z + self.offset[2] - self.ground_height
        _, _, yaw = euler_from_quaternion(quaternion)
        if self.heading is None:
            self.heading = yaw
        vx, vy, _ = velocity
        ground_speed = math.hypot(vx, vy)
        course = math.atan2(vy, vx) if ground_speed > 5.0 else yaw
        error = math.atan2(math.sin(self.heading - course), math.cos(self.heading - course))
        roll = clamp(-math.atan(0.7 * ground_speed * error / 9.81),
                     -math.radians(15), math.radians(15))
        height_error = self.altitude - height
        if integrate_height and self.last_reference_time is not None:
            dt = clamp(sample_time - self.last_reference_time, 0.0, 0.2)
            # At high speed the level-flight pitch can differ from the bridge's trim.
            self.height_integral = clamp(self.height_integral + 0.18 * height_error * dt, -6.0, 6.0)
        self.last_reference_time = sample_time
        climb_rate = 0.6 * height_error + self.height_integral
        climb = clamp(math.atan2(climb_rate, max(ground_speed, 10.0)),
                      -math.radians(descent), math.radians(12))
        return roll, climb, self.demo_target_speed

    def flight_command(self, reference, climb_angle, airspeed, dt):
        if not self.measuring:
            return super().flight_command(reference, climb_angle, airspeed, dt)
        roll, pitch, _ = super().flight_command(reference, climb_angle, airspeed, 0.0)
        return roll, pitch, self.controller.limits.throttle_max

    def publish_state(self, now, odom, hud, climb_angle, course):
        super().publish_state(now, odom, hud, climb_angle, course)
        if not self.takeover.active:
            return
        position, q, velocity = self.local_motion(odom)
        height = position.z + self.offset[2] - self.ground_height
        roll = euler_from_quaternion(q)[0]
        level_attitude = abs(velocity[2]) <= 0.5 and abs(roll) <= math.radians(5)
        throttle = self.controller.limits.throttle_max
        if not self.measuring:
            level = level_attitude and abs(height - self.altitude) <= 1.5
            if not level or self.level_since is None:
                self.level_since = now if level else None
            elif now - self.level_since >= 4.0:
                self.measuring = True
                rospy.loginfo('Full-throttle level-flight measurement started at %.0f m | throttle=%.3f',
                              self.altitude, throttle)
            return

        stamp = hud.header.stamp.to_sec()
        if stamp == self.last_hud_stamp:
            return
        self.last_hud_stamp = stamp
        steady = level_attitude and abs(height - self.altitude) <= 3.0 and abs(hud.throttle - throttle) <= 0.03
        result = self.airspeed.add(stamp, hud.airspeed, height, steady)
        if result is not None:
            self.completed = True
            rospy.loginfo('Full-throttle level-flight result | CAS=%.2f m/s | range=%.2f–%.2f m/s | throttle=%.3f',
                          *result, throttle)
            rospy.signal_shutdown('Measurement complete')


def response_step(speed, trim_flight_path, roll, climb, limits):
    climb_step = clamp(math.radians(climb), -math.asin(min(1.0, limits.sink_rate / speed)),
                       math.asin(min(1.0, limits.climb_rate / speed)))
    return (clamp(math.radians(roll), -limits.roll_max, limits.roll_max),
            trim_flight_path + climb_step, speed)


class FlightResponseTest(LevelFlightTest):
    # Duration (s) and roll / flight-path angle (degrees, ROS / nose-up).
    maneuvers = (
        ('baseline', 3.0, 0, 0),
        ('roll positive', 3.0, 20, 0),
        ('roll negative', 3.0, -30, 0),
        ('roll settle', 4.0, 0, 0),
        ('climb', 3.0, 0, 12),
        ('descent', 4.0, 0, -4),
        ('pitch settle', 4.0, 0, 0),
        ('combined climb', 3.0, 30, 8),
        ('combined reversal', 3.0, -25, -3),
        ('recovery', 4.0, 0, 0),
    )

    def __init__(self):
        super().__init__()
        self.phase_index = -1
        self.phase_started = None
        self.completed_at = None
        self.trim_flight_path = 0.0
        self.response_reference = rospy.Publisher('px4_flight_reference', Vector3Stamped, queue_size=1)

    def update(self, now, dt):
        if self.started is None:
            self.started = now
        Px4OffboardBridge.update(self, now, dt)
        if self.completed and now - self.completed_at >= .30:
            rospy.signal_shutdown('Response measurement complete')
        elif not self.completed and (self.takeover.failed or now - self.started >= 180.0):
            rospy.logerr('PX4 flight response test ended before all phases were recorded')
            rospy.signal_shutdown('Incomplete response measurement')

    def flight_reference(self, samples, sample_time, position, quaternion, velocity):
        if velocity is None or self.offset is None:
            return None
        if self.phase_index < 0:
            height = position.z + self.offset[2] - self.ground_height
            reference = self.level_reference(
                sample_time, position, quaternion, velocity,
                self.takeover.active and abs(height - self.altitude) <= 12.0, descent=12)
            self.trim_flight_path = reference[1]
        else:
            _, _, roll, climb = self.maneuvers[self.phase_index]
            reference = response_step(self.demo_target_speed, self.trim_flight_path, roll, climb,
                                      self.controller.limits)
        if reference is not None:
            self.response_reference.publish(Vector3Stamped(
                header=Header(stamp=rospy.Time.from_sec(sample_time), frame_id='world'),
                vector=Vector3(*reference)))
        return reference

    def publish_state(self, now, odom, hud, climb_angle, course):
        Px4OffboardBridge.publish_state(self, now, odom, hud, climb_angle, course)
        if not self.takeover.active or self.completed:
            return
        position, q, velocity = self.local_motion(odom)
        height = position.z + self.offset[2] - self.ground_height
        if self.phase_index < 0:
            steady = (abs(height - self.altitude) <= 5.0 and abs(velocity[2]) <= 0.8 and
                      abs(euler_from_quaternion(q)[0]) <= math.radians(5) and
                      abs(hud.airspeed - self.demo_target_speed) <= 1.0)
            if not steady:
                self.level_since = None
                return
            if self.level_since is None:
                self.level_since = now
            if now - self.level_since < 3.0:
                return
        elif now - self.phase_started < self.maneuvers[self.phase_index][1]:
            return

        if self.phase_index + 1 == len(self.maneuvers):
            self.completed = True
            self.completed_at = now
            rospy.loginfo('PX4 flight response test complete | %d phases recorded', len(self.maneuvers))
            return
        self.phase_index += 1
        self.phase_started = now
        label, _, roll, climb = self.maneuvers[self.phase_index]
        actual_roll, actual_climb, _ = response_step(
            self.demo_target_speed, self.trim_flight_path, roll, climb, self.controller.limits)
        rospy.loginfo('PX4 response step | %s | roll=%+.2f deg | flight path=%+.2f deg | CAS target=%.1f m/s',
                      label, math.degrees(actual_roll), math.degrees(actual_climb), self.demo_target_speed)


class DecelerationSequence:
    def __init__(self, from_speed, to_speed):
        if not 0.0 < to_speed < from_speed:
            raise ValueError('The lower CAS target must be positive and below the initial target')
        self.speeds = (from_speed, to_speed, from_speed, to_speed)
        self.index = 0
        self.steady_since = None

    @property
    def target(self):
        return self.speeds[self.index]

    def update(self, now, steady):
        if not steady:
            self.steady_since = None
        elif self.steady_since is None or now < self.steady_since:
            self.steady_since = now
        elif now - self.steady_since >= 3.0:
            self.steady_since = None
            if self.index == len(self.speeds) - 1:
                return 'complete'
            self.index += 1
            return 'decelerate' if self.index % 2 else 'recover'
        return None


class DecelerationTest(LevelFlightTest):
    def __init__(self):
        super().__init__()
        self.sequence = DecelerationSequence(self.demo_target_speed, float(rospy.get_param('~deceleration_speed')))
        self.reference_pub = rospy.Publisher('px4_flight_reference', Vector3Stamped, queue_size=1)
        self.completed_at = None

    def update(self, now, dt):
        if self.started is None:
            self.started = now
        Px4OffboardBridge.update(self, now, dt)
        if self.completed and now - self.completed_at >= .35:
            rospy.signal_shutdown('Deceleration measurement complete')
        elif not self.completed and (self.takeover.failed or now - self.started >= 240.0):
            rospy.logerr('PX4 deceleration test incomplete | target CAS %.1f m/s', self.sequence.target)
            rospy.signal_shutdown('Incomplete deceleration measurement')

    def flight_reference(self, samples, sample_time, position, quaternion, velocity):
        if velocity is None or self.offset is None:
            return None
        height = position.z + self.offset[2] - self.ground_height
        roll, climb, _ = self.level_reference(
            sample_time, position, quaternion, velocity,
            self.takeover.active and abs(height - self.altitude) <= 12.0, descent=12)
        reference = (roll, climb, self.sequence.target)
        self.reference_pub.publish(Vector3Stamped(
            header=Header(stamp=rospy.Time.from_sec(sample_time), frame_id='world'),
            vector=Vector3(*reference)))
        return reference

    def publish_state(self, now, odom, hud, climb_angle, course):
        Px4OffboardBridge.publish_state(self, now, odom, hud, climb_angle, course)
        if not self.takeover.active or self.completed:
            return
        position, q, velocity = self.local_motion(odom)
        height = position.z + self.offset[2] - self.ground_height
        steady = (abs(height - self.altitude) <= 5.0 and abs(velocity[2]) <= .8 and
                  abs(euler_from_quaternion(q)[0]) <= math.radians(5.) and
                  abs(hud.airspeed - self.sequence.target) <= .7)
        event = self.sequence.update(now, steady)
        if event == 'complete':
            self.completed = True
            self.completed_at = now
            rospy.loginfo('PX4 deceleration test complete | two speed reductions recorded')
        elif event:
            rospy.loginfo('PX4 speed step | %s | target CAS %.1f m/s | actual CAS %.2f m/s',
                          event, self.sequence.target, hud.airspeed)


if __name__ == '__main__':
    rospy.init_node('px4_level_flight_test')
    if rospy.get_param('~deceleration_test', False):
        test = DecelerationTest()
    elif rospy.get_param('~response_test', False):
        test = FlightResponseTest()
    else:
        test = LevelFlightTest()
    try:
        test.run()
    except rospy.ROSInterruptException:
        pass
    sys.exit(0 if test.completed else 1)
