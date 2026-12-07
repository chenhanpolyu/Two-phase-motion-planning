#!/usr/bin/env python3
"""Bridge the planner to a PX4 fixed-wing SITL in the same Gazebo world."""

import math
import threading
from dataclasses import asdict, dataclass, replace
from typing import Optional

import rospy
import tf2_ros
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Point, Quaternion, TransformStamped, Vector3, Vector3Stamped
from mavros_msgs.msg import AttitudeTarget, ParamValue, State, VFR_HUD
from mavros_msgs.srv import CommandBool, ParamGet, ParamSet, SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from tf.transformations import euler_from_quaternion, quaternion_from_euler, quaternion_matrix


# Gazebo Classic projects its world into GPS using 6353000 m. PX4 projects
# that GPS back into local coordinates using 6371000 m.
PX4_TO_GAZEBO_XY_SCALE = 6_353_000.0 / 6_371_000.0


def world_velocity(quaternion, velocity):
    """MAVROS Odometry linear velocity is in the FLU child frame."""
    return quaternion_matrix(quaternion)[:3, :3].dot(velocity)


def clamp(value, lower, upper):
    return max(lower, min(value, upper))


@dataclass(frozen=True)
class FlightLimits:
    """Shared limits in m/s, radians, radians per second and normalized throttle."""

    airspeed_min: float
    airspeed_max: float
    airspeed_stall: float
    roll_max: float
    pitch_min: float
    pitch_max: float
    roll_rate: float
    pitch_rate_down: float
    pitch_rate_up: float
    yaw_rate: float
    throttle_min: float
    throttle_max: float
    throttle_trim: float
    climb_rate: float
    sink_rate: float
    pitch_trim: float = math.radians(2.0)
    speed_kp: float = 0.045
    speed_ki: float = 0.02

    @classmethod
    def from_px4(cls, read_param, demo_roll_max, demo_min_speed, demo_max_speed):
        params = {}
        for name in ('FW_AIRSPD_MIN', 'FW_AIRSPD_MAX', 'FW_AIRSPD_STALL', 'FW_R_LIM',
                     'FW_P_LIM_MIN', 'FW_P_LIM_MAX', 'FW_R_RMAX', 'FW_P_RMAX_NEG',
                     'FW_P_RMAX_POS', 'FW_Y_RMAX', 'FW_THR_MIN', 'FW_THR_MAX', 'FW_THR_TRIM',
                     'FW_T_CLMB_MAX', 'FW_T_SINK_MAX'):
            value = read_param(name)
            if not math.isfinite(value):
                raise ValueError(f'PX4 parameter {name} is not finite')
            params[name] = value

        stall_speed = params['FW_AIRSPD_STALL']
        if not 0.0 < stall_speed <= params['FW_AIRSPD_MIN'] < params['FW_AIRSPD_MAX']:
            raise ValueError('PX4 stall, minimum and maximum airspeeds are inconsistent')
        min_speed = max(demo_min_speed, params['FW_AIRSPD_MIN'])
        max_speed = min(demo_max_speed, params['FW_AIRSPD_MAX'])
        if not all(map(math.isfinite, (demo_min_speed, demo_max_speed))) or min_speed >= max_speed:
            raise ValueError('PX4 and demo airspeed limits do not overlap')

        radians = math.radians
        roll_max = min(demo_roll_max, radians(params['FW_R_LIM']))
        pitch_min = max(radians(-15.0), radians(params['FW_P_LIM_MIN']))
        pitch_max = min(radians(25.0), radians(params['FW_P_LIM_MAX']))
        if not math.isfinite(demo_roll_max) or not 0.0 < roll_max < 1.57 or not pitch_min < cls.pitch_trim < pitch_max:
            raise ValueError('PX4 and demo attitude limits are inconsistent')
        rates = tuple(radians(params[name]) for name in ('FW_R_RMAX', 'FW_P_RMAX_NEG', 'FW_P_RMAX_POS', 'FW_Y_RMAX'))
        if min(rates) <= 0.0:
            raise ValueError('PX4 attitude rate limits must be positive')

        if not 0.0 <= params['FW_THR_MIN'] < params['FW_THR_MAX'] <= 1.0:
            raise ValueError('PX4 throttle limits must be ordered within [0, 1]')
        throttle_min = max(0.05, params['FW_THR_MIN'])
        throttle_max = min(0.6, params['FW_THR_MAX'])
        throttle_trim = params['FW_THR_TRIM']
        # Require authority on both sides of trim after conversion to float32 in the planner.
        if not throttle_min + 1e-7 < throttle_trim < throttle_max - 1e-7:
            raise ValueError('PX4 trim throttle must be inside the shared throttle range')
        climb_rate, sink_rate = params['FW_T_CLMB_MAX'], params['FW_T_SINK_MAX']
        if min(climb_rate, sink_rate) <= 0.0:
            raise ValueError('PX4 climb and sink limits must be positive')
        return cls(min_speed, max_speed, stall_speed, roll_max, pitch_min, pitch_max, *rates,
                   throttle_min, throttle_max, throttle_trim, climb_rate, sink_rate)


class FlightController:
    """Outer flight-path and airspeed loops for the standard PX4 Plane model."""

    def __init__(self, limits):
        self.limits = limits
        self.speed_integral = 0.0

    def command(self, reference, climb_angle, airspeed, dt):
        limits = self.limits
        roll, climb_target, speed_target = reference
        speed_target = clamp(speed_target, limits.airspeed_min, limits.airspeed_max)
        speed_error = speed_target - airspeed
        proportional = limits.throttle_trim + limits.speed_kp * speed_error
        integral = clamp(self.speed_integral + limits.speed_ki * speed_error * dt,
                         limits.throttle_min - limits.throttle_trim, limits.throttle_max - limits.throttle_trim)
        requested_throttle = proportional + integral
        throttle = clamp(requested_throttle, limits.throttle_min, limits.throttle_max)
        if throttle == requested_throttle or (
            (throttle == limits.throttle_max and speed_error < 0.0)
            or (throttle == limits.throttle_min and speed_error > 0.0)
        ):
            self.speed_integral = integral

        # FLU uses a negative pitch angle for nose-up attitude.
        nose_up = limits.pitch_trim + climb_target + (climb_target - climb_angle)
        pitch = -clamp(nose_up, limits.pitch_min, limits.pitch_max)
        return clamp(roll, -limits.roll_max, limits.roll_max), pitch, throttle


@dataclass(frozen=True)
class Step:
    action: Optional[str] = None
    publish_odom: bool = False
    publish_setpoint: bool = False
    failure: str = ''


class Takeover:
    """Runway takeoff, verified Offboard entry, and one-way flight abort."""

    def __init__(self):
        self.configured = False
        self.arm_requested = False
        self.was_armed = False
        self.stream_start = None
        self.offboard_requested = False
        self.active = False
        self.failed = False

    def fail(self, reason):
        self.failed = True
        return Step(failure=reason)

    def update(self, now, mode, armed, telemetry_ready, airborne, reference_ready, *, handover_ready=False):
        if self.failed:
            return Step()
        if self.active:
            if not armed or mode != 'OFFBOARD':
                return self.fail('PX4 left armed Offboard mode')
            if not telemetry_ready or not reference_ready:
                return self.fail('PX4 feedback or planner reference timed out')
            return Step(publish_odom=True, publish_setpoint=True)
        if self.was_armed and not armed:
            return self.fail('PX4 disarmed during takeoff')
        if not telemetry_ready:
            self.stream_start = None
            return Step()
        if not armed:
            if not self.configured:
                return Step(action='configure')
            if mode != 'AUTO.TAKEOFF':
                return Step(action='takeoff')
            self.arm_requested = True
            return Step(action='arm')

        if not self.arm_requested or mode not in ('AUTO.TAKEOFF', 'AUTO.LOITER', 'OFFBOARD'):
            return self.fail('PX4 is armed outside the demo takeoff sequence')
        self.was_armed = True
        if mode == 'OFFBOARD':
            if not self.offboard_requested or not reference_ready:
                return self.fail('PX4 entered Offboard without a current demo reference')
            self.active = True
            return Step(publish_odom=True, publish_setpoint=True)
        if not airborne or not reference_ready:
            self.stream_start = None
            return Step(publish_odom=airborne)
        if self.stream_start is None or now < self.stream_start:
            self.stream_start = now
        if handover_ready and now - self.stream_start >= 1.1:
            self.offboard_requested = True
            return Step(action='offboard', publish_odom=True, publish_setpoint=True)
        return Step(publish_odom=True, publish_setpoint=True)


class Px4OffboardBridge:
    def __init__(self):
        self.model_name = rospy.get_param('~model_name', 'suav1')
        self.takeoff_altitude = float(rospy.get_param('~takeoff_altitude', 15.0))
        if not math.isfinite(self.takeoff_altitude) or self.takeoff_altitude < 8.0:
            raise ValueError('The demo runway takeoff altitude must be at least 8 m')
        self.base_link = rospy.get_namespace().strip('/') + '/base_link'
        self.demo_roll_max = math.radians(rospy.get_param('motion_primitive/max_roll_angle', 35.0))
        self.demo_min_speed = float(rospy.get_param('motion_primitive/min_speed', 3.0))
        self.demo_max_speed = float(rospy.get_param('motion_primitive/max_speed', 45.0))
        self.demo_target_speed = float(rospy.get_param('motion_primitive/V', 15.5))
        ceiling = rospy.get_param('~airspeed_max_ceiling', 0.0)
        self.airspeed_max_ceiling = self.demo_max_speed if ceiling == 'auto' else float(ceiling)
        if not math.isfinite(self.airspeed_max_ceiling) or self.airspeed_max_ceiling < 0.0:
            raise ValueError('airspeed_max_ceiling must be auto or a finite nonnegative speed')
        self.controller = None
        self.takeover = Takeover()
        self.offset = None
        self.ground_height = None
        self.samples = {}
        self.lock = threading.Lock()
        self.worker = None
        self.action_result = None
        self.next_request = 0.0

        self.odometry = rospy.Publisher('odom', Odometry, queue_size=1)
        self.setpoint = rospy.Publisher('mavros/setpoint_raw/attitude', AttitudeTarget, queue_size=1)
        self.transform = tf2_ros.TransformBroadcaster()
        self.set_mode = rospy.ServiceProxy('mavros/set_mode', SetMode)
        self.arm = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)
        self.get_param = rospy.ServiceProxy('mavros/param/get', ParamGet)
        self.set_param = rospy.ServiceProxy('mavros/param/set', ParamSet)
        self.gazebo_sub = rospy.Subscriber(
            '/gazebo/model_states', ModelStates, self.receive, 'gazebo', queue_size=1
        )
        self.subscribers = [
            rospy.Subscriber('mavros/state', State, self.receive, 'state', queue_size=1),
            rospy.Subscriber('mavros/local_position/odom', Odometry, self.receive, 'odom', queue_size=1),
            rospy.Subscriber('mavros/vfr_hud', VFR_HUD, self.receive, 'hud', queue_size=1),
            rospy.Subscriber('px4_flight_reference', Vector3Stamped, self.receive, 'reference', queue_size=1),
        ]

    def receive(self, message, name):
        with self.lock:
            self.samples[name] = (message, rospy.get_time())

    @staticmethod
    def fresh(samples, name, now, timeout):
        sample = samples.get(name)
        if sample and 0.0 <= now - sample[1] <= timeout:
            return sample[0]
        return None

    def request(self, action, now):
        if not action or now < self.next_request or (self.worker and self.worker.is_alive()):
            return
        self.next_request = now + 1.0
        self.worker = threading.Thread(target=self.run_request, args=(action,), daemon=True)
        self.worker.start()

    def run_request(self, action):
        limits = None
        try:
            if action == 'configure':
                runway = self.set_param('RWTO_TKOFF', ParamValue(integer=1)).success
                altitude = runway and self.set_param('MIS_TAKEOFF_ALT', ParamValue(real=self.takeoff_altitude)).success
                success = runway and altitude
                if success:
                    limits = self.configure_flight_limits()
                    rospy.set_param('px4_flight_limits', asdict(limits))
            elif action == 'arm':
                success = self.arm(True).success
            else:
                mode = 'AUTO.TAKEOFF' if action == 'takeoff' else 'OFFBOARD'
                success = self.set_mode(custom_mode=mode).mode_sent
        except (rospy.ServiceException, rospy.ROSException, ValueError) as error:
            rospy.logwarn_throttle(5.0, 'PX4 %s request unavailable: %s', action, error)
            return
        if not success:
            rospy.logwarn_throttle(5.0, 'Waiting for PX4 to accept %s request', action)
        with self.lock:
            self.action_result = (action, success, limits)

    def read_px4_param(self, name):
        response = self.get_param(name)
        if not response.success:
            raise ValueError(f'PX4 parameter {name} is unavailable from MAVROS')
        return response.value.real

    def configure_flight_limits(self):
        limits = FlightLimits.from_px4(self.read_px4_param, self.demo_roll_max,
                                       self.demo_min_speed, self.demo_max_speed)
        target = self.demo_target_speed
        requested_max = min(target * 1.3, self.airspeed_max_ceiling, self.demo_max_speed)
        if not limits.airspeed_min <= target <= max(limits.airspeed_max, requested_max):
            raise ValueError(f'Demo airspeed {target:.1f} m/s is outside the shared range and automatic limit')

        current_max = limits.airspeed_max
        if requested_max > current_max and not math.isclose(requested_max, current_max, rel_tol=1e-6):
            if not self.set_param('FW_AIRSPD_MAX', ParamValue(real=requested_max)).success:
                raise ValueError('PX4 rejected the FW_AIRSPD_MAX update')
            actual = self.read_px4_param('FW_AIRSPD_MAX')
            if not math.isclose(actual, requested_max, rel_tol=1e-6):
                raise ValueError(f'FW_AIRSPD_MAX readback {actual:.3f} m/s differs from {requested_max:.3f} m/s')
            limits = replace(limits, airspeed_max=min(actual, self.demo_max_speed))
            rospy.loginfo('PX4 FW_AIRSPD_MAX raised from %.2f to %.2f m/s for target %.2f m/s',
                          current_max, actual, target)

        if target > limits.airspeed_max:
            raise ValueError(f'Demo airspeed {target:.1f} m/s exceeds the confirmed shared range')
        return limits

    def flight_command(self, reference, climb_angle, airspeed, dt):
        return self.controller.command(reference, climb_angle, airspeed, dt)

    def flight_reference(self, samples, sample_time, position, quaternion, velocity):
        target = self.fresh(samples, 'reference', sample_time, 0.65)
        return (target.vector.x, target.vector.y, target.vector.z) if target else None

    def update(self, now, dt):
        with self.lock:
            samples = self.samples.copy()
            sample_time = rospy.get_time()
            result, self.action_result = self.action_result, None
        if result and result[:2] == ('configure', True):
            self.controller = FlightController(result[2])
            self.takeover.configured = True
            limits = self.controller.limits
            rospy.loginfo('PX4 runway takeoff configured to %.1f m | avoidance airspeed %.1f–%.1f m/s | bank ±%.1f°',
                          self.takeoff_altitude, limits.airspeed_min, limits.airspeed_max, math.degrees(limits.roll_max))

        state = self.fresh(samples, 'state', sample_time, 3.0)
        odom = self.fresh(samples, 'odom', sample_time, 0.5)
        gazebo = self.fresh(samples, 'gazebo', sample_time, 1.0)
        hud = self.fresh(samples, 'hud', sample_time, 0.8)
        position, quaternion, velocity = self.local_motion(odom)
        reference = self.flight_reference(samples, sample_time, position, quaternion, velocity)
        reference_ready = reference is not None and all(map(math.isfinite, reference)) and reference[2] > 0
        armed = bool(state and state.armed)
        # Match the two ENU coordinate systems at the stationary runway position.
        if state and state.connected and not armed and velocity is not None and gazebo:
            self.align_at_rest(gazebo, position, velocity)
        if armed and self.offset is not None and self.gazebo_sub is not None:
            self.gazebo_sub.unregister()
            self.gazebo_sub = None

        valid_speed = hud is not None and math.isfinite(hud.airspeed) and hud.airspeed > 1.0
        feedback_ready = bool(state and state.connected and velocity is not None and self.offset is not None)
        telemetry_ready = feedback_ready and (not self.takeover.active or valid_speed)
        height_gain = position.z + self.offset[2] - self.ground_height if feedback_ready else 0.0
        # Prime the stream during climb so the one-second PX4 warm-up has
        # already elapsed when the handover altitude and airspeed coincide.
        airborne = feedback_ready and valid_speed and height_gain >= 4.0
        handover_ready = (
            airborne and height_gain >= self.takeoff_altitude - 4.0 and self.controller is not None
            and max(11.0, self.controller.limits.airspeed_min) <= hud.airspeed <= self.controller.limits.airspeed_max
        )
        was_active = self.takeover.active
        step = self.takeover.update(now, state.mode if state else '', armed, telemetry_ready, airborne,
                                    reference_ready, handover_ready=handover_ready)
        if step.failure:
            rospy.logerr('PX4 demo stopped sending setpoints: %s', step.failure)
            if was_active and not (telemetry_ready and reference_ready):
                rospy.logerr('PX4 inputs at stop | state=%s | local_position=%s | airspeed=%s | reference=%s',
                             bool(state and state.connected), velocity is not None, valid_speed, reference_ready)
        if self.takeover.active and not was_active:
            rospy.loginfo('PX4 accepted Offboard control for obstacle avoidance')
        if step.publish_setpoint and self.takeover.stream_start == now:
            rospy.loginfo('Priming PX4 Offboard stream at %.1f m above the runway, airspeed %.1f m/s',
                          height_gain, hud.airspeed)

        if not step.publish_odom:
            self.request(step.action, now)
            return
        if not valid_speed:
            return
        vx, vy, vz = velocity
        climb_angle = math.atan2(vz, math.hypot(vx, vy))
        yaw = euler_from_quaternion(quaternion)[2]
        course = math.atan2(vy, vx) if math.hypot(vx, vy) > 1.0 else yaw
        self.publish_state(now, odom, hud, climb_angle, course)
        if step.publish_setpoint:
            roll, pitch, throttle = self.flight_command(
                reference, climb_angle, hud.airspeed, dt if self.takeover.active else 0.0
            )
            message = AttitudeTarget(
                header=Header(stamp=rospy.Time.from_sec(now), frame_id='world'),
                type_mask=AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE | AttitudeTarget.IGNORE_YAW_RATE,
                orientation=Quaternion(*quaternion_from_euler(roll, pitch, yaw)),
                thrust=throttle,
            )
            self.setpoint.publish(message)
        self.request(step.action, now)

    @staticmethod
    def local_motion(odom):
        if odom is None:
            return None, None, None
        position = odom.pose.pose.position
        q = odom.pose.pose.orientation
        quaternion = (q.x, q.y, q.z, q.w)
        linear = odom.twist.twist.linear
        components = (position.x, position.y, position.z, linear.x, linear.y, linear.z) + quaternion
        if not all(map(math.isfinite, components)) or sum(value * value for value in quaternion) < 0.5:
            return position, quaternion, None
        return position, quaternion, world_velocity(quaternion, (linear.x, linear.y, linear.z))

    def align_at_rest(self, gazebo, position, velocity):
        if math.hypot(velocity[0], velocity[1]) > 0.5 or self.model_name not in gazebo.name:
            return
        index = gazebo.name.index(self.model_name)
        ground_speed = gazebo.twist[index].linear
        if math.hypot(ground_speed.x, ground_speed.y) > 0.5 or abs(ground_speed.z) > 0.5:
            return
        world = gazebo.pose[index].position
        self.offset = (world.x - PX4_TO_GAZEBO_XY_SCALE * position.x,
                       world.y - PX4_TO_GAZEBO_XY_SCALE * position.y,
                       world.z - position.z)
        self.ground_height = world.z

    def publish_state(self, now, odom, hud, climb_angle, course):
        local = odom.pose.pose.position
        position = Point(PX4_TO_GAZEBO_XY_SCALE * local.x + self.offset[0],
                         PX4_TO_GAZEBO_XY_SCALE * local.y + self.offset[1],
                         local.z + self.offset[2])
        report = Odometry(header=Header(stamp=rospy.Time.from_sec(now), frame_id='world'), child_frame_id=self.base_link)
        report.pose.pose.position = position
        report.pose.pose.orientation = odom.pose.pose.orientation
        # The planner's PX4 odometry convention includes airspeed, flight angles and the bridge's PI state.
        report.twist.twist.linear = Vector3(hud.airspeed, climb_angle, course)
        report.twist.twist.angular.x = hud.throttle if math.isfinite(hud.throttle) else 0.0
        report.twist.twist.angular.z = self.controller.speed_integral
        self.odometry.publish(report)
        if self.takeover.active:
            rospy.loginfo_throttle(
                1.0, 'PX4 flight | position (x,y,z)=(%.1f, %.1f, %.1f) m | airspeed=%.1f m/s',
                position.x, position.y, position.z, hud.airspeed,
            )

        transform = TransformStamped(header=report.header, child_frame_id=report.child_frame_id)
        transform.transform.translation = Vector3(position.x, position.y, position.z)
        transform.transform.rotation = report.pose.pose.orientation
        self.transform.sendTransform(transform)

    def run(self):
        rate = rospy.Rate(20, reset=True)
        previous = rospy.get_time()
        rospy.loginfo('Waiting for PX4 SITL, Gazebo aircraft and a valid local position')
        while not rospy.is_shutdown():
            now = rospy.get_time()
            self.update(now, clamp(now - previous, 0.0, 0.2))
            previous = now
            rate.sleep()


if __name__ == '__main__':
    rospy.init_node('px4_offboard_bridge')
    try:
        Px4OffboardBridge().run()
    except rospy.ROSInterruptException:
        pass
