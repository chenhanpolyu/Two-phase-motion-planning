#!/usr/bin/env python3
"""Verify a lateral obstacle bypass using Gazebo model poses and PX4 mode."""
import math
import threading

import rospy
from gazebo_msgs.msg import ModelStates
from mavros_msgs.msg import State


def segment_intersects_cylinder(start, end, center, radius, height):
    """Check the closest horizontal point on the segment within the cylinder caps."""
    half_height = height / 2.0
    dz = end[2] - start[2]
    z = start[2] - center[2]
    low, high = 0.0, 1.0
    if dz == 0:
        if abs(z) > half_height:
            return False
    else:
        cuts = sorted(((-half_height - z) / dz, (half_height - z) / dz))
        low, high = max(low, cuts[0]), min(high, cuts[1])
        if low > high:
            return False

    x, y = start[0] - center[0], start[1] - center[1]
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared:
        closest = -(x * dx + y * dy) / length_squared
        fraction = max(low, min(high, closest))
    else:
        fraction = low
    return math.hypot(x + fraction * dx, y + fraction * dy) <= radius


class SmokeFlight:
    def __init__(self, center, radius, height, target, final_tolerance=55.0,
                 height_tolerance=8.0, margin=1.0):
        self.center, self.radius, self.height = center, radius, height
        self.target = target
        self.final_tolerance, self.height_tolerance = final_tolerance, height_tolerance
        self.margin = margin
        dimensions = (radius, height, final_tolerance, height_tolerance, margin)
        if not all(math.isfinite(value) and value > 0 for value in dimensions):
            raise ValueError("cylinder dimensions, tolerances and margin must be positive")
        if not all(math.isfinite(value) for value in (*center, *target)):
            raise ValueError("target and obstacle coordinates must be finite")
        if target[0] <= center[0] + radius:
            raise ValueError("the smoke waypoint must lie east of the obstacle")

        self.offboard = False
        self.passed, self.reason = None, "waiting for an armed OFFBOARD flight"
        self.previous, self.crossing, self.closest = None, None, None
        self.minimum_clearance = math.inf
        self.route = []

    def finish(self, passed, reason):
        if self.passed is None:
            self.passed, self.reason = passed, reason

    def set_offboard(self, active):
        if self.offboard and not active:
            self.finish(False, "PX4 left armed OFFBOARD before reaching the target")
        self.offboard = active

    def observe(self, position):
        if not self.offboard or self.passed is not None:
            return
        if not all(math.isfinite(value) for value in position):
            return
        if not self.route or math.dist(position, self.route[-1]) >= 5.0:
            self.route.append(position)

        x, y, z = (value - origin for value, origin in zip(position, self.center))
        radial = math.hypot(x, y) - self.radius
        vertical = abs(z) - self.height / 2.0
        clearance = math.hypot(max(radial, 0.0), max(vertical, 0.0)) + min(max(radial, vertical), 0.0)
        if clearance < self.minimum_clearance:
            self.minimum_clearance, self.closest = clearance, position

        previous = self.previous
        self.previous = position
        if previous is None:
            if x >= -self.radius or not segment_intersects_cylinder(
                    position, self.target, self.center, self.radius, self.height):
                self.finish(False, "the direct approach from OFFBOARD entry does not cross the obstacle")
                return
            previous = position

        if segment_intersects_cylinder(previous, position, self.center,
                                       self.radius + self.margin, self.height + 2.0 * self.margin):
            self.finish(False, "the swept aircraft reference point breached the obstacle clearance margin")
            return

        if self.crossing is None and previous[0] < self.center[0] <= position[0]:
            fraction = (self.center[0] - previous[0]) / (position[0] - previous[0])
            self.crossing = tuple(a + fraction * (b - a) for a, b in zip(previous, position))
            if (abs(self.crossing[1] - self.center[1]) <= self.radius
                    or abs(self.crossing[2] - self.center[2]) > self.height / 2.0):
                self.finish(False, "the observed centre crossing was not a lateral bypass")
                return

        if (self.crossing is not None and x > self.radius
                and math.dist(position[:2], self.target[:2]) <= self.final_tolerance
                and abs(position[2] - self.target[2]) <= self.height_tolerance):
            self.finish(True, "lateral bypass and target approach verified in armed OFFBOARD")

    def summary(self):
        route = list(self.route)
        if self.previous is not None and route[-1] != self.previous:
            route.append(self.previous)
        return dict(passed=self.passed, reason=self.reason, target=self.target,
                    crossing=self.crossing or [], closest=self.closest or [],
                    minimum_sampled_clearance_m=self.minimum_clearance if self.closest else [],
                    required_clearance_m=self.margin, route=route)


def xyz(point):
    return point.x, point.y, point.z


class GazeboSmokeObserver:
    def __init__(self):
        self.model = rospy.get_param("~model_name", "suav1")
        self.obstacle = rospy.get_param("~obstacle_name", "px4_smoke_obstacle")
        obstacles = rospy.get_param("static_obstacles")
        obstacle = obstacles["obs1"]
        waypoint = rospy.get_param("waypoints/wp1")
        height = float(obstacle.get("height", obstacles.get("height", 36.2743)))
        center = (float(obstacle["x"]), float(obstacle["y"]), float(obstacle.get("z", height / 2.0)))
        target = (float(rospy.get_param("~target_x", waypoint["x"])), float(waypoint["y"]), float(waypoint["h"]))
        self.flight = SmokeFlight(center, float(obstacle["r"]), height, target,
                                  float(rospy.get_param("~final_tolerance", 55.0)),
                                  float(rospy.get_param("~height_tolerance", 8.0)),
                                  float(rospy.get_param("~clearance_margin", 1.0)))
        self.timeout = float(rospy.get_param("~timeout", 90.0))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("smoke validation timeout must be positive")

        self.lock = threading.Lock()
        self.start = rospy.Time.now()
        self.reported = self.saw_obstacle = False
        if rospy.has_param("~passed"):
            rospy.delete_param("~passed")
        rospy.set_param("~summary", {"status": "waiting"})
        self.state_sub = rospy.Subscriber("mavros/state", State, self.on_state, queue_size=10)
        self.model_sub = rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_models, queue_size=20)
        self.timer = rospy.Timer(rospy.Duration(0.5), self.on_timer, reset=True)
        rospy.loginfo("PX4 smoke checker waiting for %s and an armed OFFBOARD flight", self.model)

    def on_state(self, message):
        with self.lock:
            self.flight.set_offboard(message.connected and message.armed and message.mode == "OFFBOARD")
            self.report()

    def on_models(self, message):
        if self.model not in message.name or self.obstacle not in message.name:
            return
        with self.lock:
            center = xyz(message.pose[message.name.index(self.obstacle)].position)
            if not all(math.isfinite(value) for value in center) or math.dist(center, self.flight.center) > 0.05:
                self.flight.finish(False, "Gazebo obstacle pose differs from the smoke task configuration")
            else:
                if not self.saw_obstacle:
                    self.flight.center = center
                self.saw_obstacle = True
                self.flight.observe(xyz(message.pose[message.name.index(self.model)].position))
            self.report()

    def on_timer(self, _event):
        with self.lock:
            now = rospy.Time.now()
            if now < self.start:
                self.flight.finish(False, "simulation time reset during validation")
            elif (now - self.start).to_sec() >= self.timeout:
                if not self.saw_obstacle:
                    self.flight.finish(False, "timed out waiting for Gazebo aircraft and obstacle poses")
                else:
                    self.flight.finish(False, "timed out waiting for the OFFBOARD bypass and target approach")
            self.report()

    def report(self):
        if self.reported or self.flight.passed is None:
            return
        self.reported = True
        summary = self.flight.summary()
        rospy.set_param("~summary", summary)
        rospy.set_param("~passed", self.flight.passed)
        if self.flight.passed:
            rospy.loginfo("PX4 avoidance PASS: %s, sampled clearance %.2f m",
                          self.flight.reason, self.flight.minimum_clearance)
        else:
            rospy.logerr("PX4 avoidance FAIL: %s", self.flight.reason)


if __name__ == "__main__":
    rospy.init_node("verify_px4_avoidance")
    GazeboSmokeObserver()
    rospy.spin()
