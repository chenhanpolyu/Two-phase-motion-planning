#!/usr/bin/env python3
import math
import struct
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

import px4_offboard_bridge as bridge
from px4_offboard_bridge import FlightController, Takeover, world_velocity
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Point, Pose, Twist, Vector3, Vector3Stamped
from mavros_msgs.msg import VFR_HUD
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_euler


class Px4BridgeTest(unittest.TestCase):
    def setUp(self):
        self.px4 = {
            'FW_AIRSPD_MIN': 10.0, 'FW_AIRSPD_MAX': 20.0, 'FW_AIRSPD_STALL': 7.0,
            'FW_R_LIM': 50.0, 'FW_P_LIM_MIN': -15.0, 'FW_P_LIM_MAX': 30.0,
            'FW_R_RMAX': 70.0, 'FW_P_RMAX_NEG': 60.0, 'FW_P_RMAX_POS': 60.0,
            'FW_Y_RMAX': 50.0, 'FW_THR_MIN': 0.05, 'FW_THR_MAX': 0.6, 'FW_THR_TRIM': 0.25,
            'FW_T_CLMB_MAX': 8.0, 'FW_T_SINK_MAX': 2.7,
        }

    def flight_limits(self):
        return bridge.FlightLimits.from_px4(self.px4.__getitem__, math.radians(35), 3.0, 45.0)

    def test_flight_limits_intersect_demo_bounds_and_live_px4_settings(self):
        self.px4.update(FW_R_LIM=25.0, FW_P_LIM_MIN=-10.0, FW_THR_MIN=0.1, FW_THR_MAX=0.5,
                        FW_P_RMAX_NEG=45.0, FW_P_RMAX_POS=50.0)
        limits = bridge.FlightLimits.from_px4(self.px4.__getitem__, math.radians(35), 12.0, 18.0)
        self.assertEqual((limits.airspeed_min, limits.airspeed_max, limits.airspeed_stall), (12.0, 18.0, 7.0))
        self.assertAlmostEqual(limits.roll_max, math.radians(25))
        self.assertAlmostEqual(limits.pitch_min, math.radians(-10))
        self.assertAlmostEqual(limits.pitch_max, math.radians(25))
        self.assertAlmostEqual(limits.roll_rate, math.radians(70))
        self.assertAlmostEqual(limits.pitch_rate_down, math.radians(45))
        self.assertAlmostEqual(limits.pitch_rate_up, math.radians(50))
        self.assertAlmostEqual(limits.yaw_rate, math.radians(50))
        self.assertEqual((limits.throttle_min, limits.throttle_max, limits.throttle_trim), (0.1, 0.5, 0.25))
        self.assertEqual((limits.climb_rate, limits.sink_rate), (8.0, 2.7))
        result = FlightController(limits).command((0.6, -0.5, 15.5), 0.0, 19.0, 0.05)
        self.assertEqual(result, (limits.roll_max, -limits.pitch_min, limits.throttle_min))

    def test_invalid_px4_values_fail_configuration(self):
        for param, value in [('FW_R_RMAX', float('nan')), ('FW_AIRSPD_MIN', 22.0),
                             ('FW_P_RMAX_NEG', -10.0), ('FW_P_LIM_MAX', 1.0), ('FW_T_SINK_MAX', 0.0),
                             ('FW_THR_TRIM', 0.6000000238418579), ('FW_THR_TRIM', 0.8)]:
            with self.subTest(param=param), patch.dict(self.px4, {param: value}):
                with self.assertRaises(ValueError):
                    self.flight_limits()

    def configuring_node(self, target=15.5):
        node = bridge.Px4OffboardBridge.__new__(bridge.Px4OffboardBridge)
        node.takeoff_altitude = 15.0
        node.demo_roll_max = math.radians(35)
        node.demo_min_speed, node.demo_max_speed = 3.0, 45.0
        node.demo_target_speed = target
        node.airspeed_max_ceiling = 45.0
        node.set_param = Mock(return_value=SimpleNamespace(success=True))
        node.lock = threading.Lock()
        node.action_result = None

        def get_param(name):
            return SimpleNamespace(success=name in self.px4, value=SimpleNamespace(real=self.px4.get(name, 0.0)))

        node.get_param = Mock(side_effect=get_param)
        return node

    def test_configure_publishes_a_complete_snapshot_only_after_all_reads_succeed(self):
        node = self.configuring_node()
        node.airspeed_max_ceiling = 0.0
        with patch.object(bridge.rospy, 'set_param') as publish, patch.object(bridge.rospy, 'logwarn_throttle'):
            with patch.dict(self.px4, clear=True):
                node.run_request('configure')
            publish.assert_not_called()
            self.assertIsNone(node.action_result)
            with patch.dict(self.px4, {'FW_AIRSPD_MAX': 14.0}):
                node.run_request('configure')
            publish.assert_not_called()
            self.assertIsNone(node.action_result)
            node.get_param.reset_mock()
            node.run_request('configure')
            self.assertEqual({call.args[0] for call in node.get_param.call_args_list}, set(self.px4))
            self.assertEqual(publish.call_count, 1)
            self.assertEqual(publish.call_args.args[0], 'px4_flight_limits')
            self.assertEqual(publish.call_args.args[1], vars(self.flight_limits()))
            self.assertEqual(node.action_result, ('configure', True, self.flight_limits()))

    def test_configure_raises_airspeed_limit_and_publishes_the_readback(self):
        cases = ((19.5, 45.0, 25.35), (20.0, 45.0, 26.0), (21.0, 24.0, 24.0))
        for target, ceiling, expected in cases:
            with self.subTest(target=target), patch.dict(self.px4):
                node = self.configuring_node(target)
                node.airspeed_max_ceiling = ceiling
                service_calls = Mock()
                service_calls.attach_mock(node.get_param, 'read')
                service_calls.attach_mock(node.set_param, 'write')

                def set_param(name, value):
                    if name == 'FW_AIRSPD_MAX':
                        self.px4[name] = struct.unpack('f', struct.pack('f', value.real))[0]
                    return SimpleNamespace(success=True)

                node.set_param.side_effect = set_param
                with patch.object(bridge.rospy, 'set_param') as publish, \
                        patch.object(bridge.rospy, 'logwarn_throttle'):
                    service_calls.attach_mock(publish, 'publish')
                    node.run_request('configure')

                writes = [(index, entry.args[1].real) for index, entry in enumerate(service_calls.mock_calls)
                          if entry[0] == 'write' and entry.args[0] == 'FW_AIRSPD_MAX']
                self.assertEqual(len(writes), 1)
                index, requested = writes[0]
                self.assertAlmostEqual(requested, expected)
                readback = index + 1
                self.assertEqual(service_calls.mock_calls[readback], call.read('FW_AIRSPD_MAX'))
                self.assertEqual(service_calls.mock_calls[readback + 1],
                                 call.publish('px4_flight_limits', vars(self.flight_limits())))
                self.assertEqual(node.action_result, ('configure', True, self.flight_limits()))

    def test_configure_does_not_lower_an_existing_higher_airspeed_limit(self):
        for target, current in ((15.0, 20.0), (20.0, 30.0)):
            with self.subTest(target=target), patch.dict(self.px4, FW_AIRSPD_MAX=current):
                node = self.configuring_node(target)
                with patch.object(bridge.rospy, 'set_param') as publish:
                    node.run_request('configure')
                self.assertNotIn('FW_AIRSPD_MAX', [c.args[0] for c in node.set_param.call_args_list])
                self.assertEqual(publish.call_args.args[1]['airspeed_max'], current)

    def test_configure_stays_incomplete_when_the_airspeed_limit_cannot_be_applied(self):
        cases = ((20.0, False, True), (20.0, True, True), (23.0, True, False))
        for target, write_succeeds, expected_write in cases:
            with self.subTest(target=target, write_succeeds=write_succeeds):
                node = self.configuring_node(target)
                node.airspeed_max_ceiling = 22.0
                node.set_param.side_effect = lambda name, _: SimpleNamespace(
                    success=name != 'FW_AIRSPD_MAX' or write_succeeds)
                with patch.object(bridge.rospy, 'set_param') as publish, patch.object(bridge.rospy, 'logwarn_throttle'):
                    node.run_request('configure')
                wrote_limit = 'FW_AIRSPD_MAX' in [c.args[0] for c in node.set_param.call_args_list]
                self.assertEqual(wrote_limit, expected_write)
                publish.assert_not_called()
                self.assertIsNone(node.action_result)

    def test_mavros_body_velocity_rotates_to_world_enu(self):
        quaternion = quaternion_from_euler(0.0, 0.0, math.pi / 2)
        vx, vy, vz = world_velocity(quaternion, (12.0, 0.0, 2.0))
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vy, 12.0)
        self.assertAlmostEqual(vz, 2.0)

    def test_gazebo_projection_scales_px4_position_about_the_runway_alignment(self):
        node = bridge.Px4OffboardBridge.__new__(bridge.Px4OffboardBridge)
        node.model_name = 'suav1'
        node.base_link = 'suav1/base_link'
        node.controller = FlightController(self.flight_limits())
        node.takeover = Takeover()
        node.odometry = Mock()
        node.transform = Mock()
        runway = ModelStates(name=['suav1'], pose=[Pose(position=Point(-240.0, 4.0, 0.25))],
                             twist=[Twist()])
        local_origin = Point(12.0, -8.0, 3.0)
        node.align_at_rest(runway, local_origin, (0.0, 0.0, 0.0))

        odom = Odometry()
        odom.pose.pose.position = local_origin
        node.publish_state(10.0, odom, VFR_HUD(airspeed=15.5), 0.0, 0.0)
        aligned = node.odometry.publish.call_args.args[0].pose.pose.position
        self.assertAlmostEqual(aligned.x, runway.pose[0].position.x)
        self.assertAlmostEqual(aligned.y, runway.pose[0].position.y)
        self.assertAlmostEqual(aligned.z, runway.pose[0].position.z)

        simulation_to_px4 = 6371000.0 / 6353000.0
        odom.pose.pose.position = Point(12 + 449 * simulation_to_px4, -8 - 145 * simulation_to_px4, 24.0)
        node.publish_state(20.0, odom, VFR_HUD(airspeed=15.5), 0.0, 0.0)
        report = node.odometry.publish.call_args.args[0]
        position = report.pose.pose.position
        self.assertAlmostEqual(position.x, 209.0)
        self.assertAlmostEqual(position.y, -141.0)
        self.assertAlmostEqual(position.z, 21.25)
        self.assertEqual(report.twist.twist.linear.x, 15.5)
        tf_position = node.transform.sendTransform.call_args.args[0].transform.translation
        self.assertEqual((tf_position.x, tf_position.y, tf_position.z), (position.x, position.y, position.z))

    def test_climbing_setpoint_uses_flu_pitch_sign_and_bounded_throttle(self):
        controller = FlightController(self.flight_limits())
        roll, pitch, throttle = controller.command((-0.2, 0.1, 15.5), 0.0, 12.0, 0.05)
        self.assertAlmostEqual(roll, -0.2)
        self.assertLess(pitch, 0.0)
        self.assertGreater(throttle, 0.25)
        for _ in range(100):
            _, _, throttle = controller.command((0.0, 0.0, 15.5), 0.0, 3.0, 0.05)
        self.assertEqual(throttle, 0.6)
        _, _, throttle = controller.command((0.0, 0.0, 15.5), 0.0, 17.0, 0.05)
        self.assertLess(throttle, 0.25)

    def test_feedback_received_after_the_timer_tick_is_fresh_in_the_snapshot(self):
        node = self.configuring_node()
        node.offset = (0.0, 0.0, 0.0)
        node.ground_height = 0.0
        node.gazebo_sub = None
        node.takeover = Takeover()
        node.takeover.active = True
        node.controller = FlightController(self.flight_limits())
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        inputs = {
            'state': bridge.State(connected=True, armed=True, mode='OFFBOARD'),
            'odom': odom,
            'hud': VFR_HUD(airspeed=20.0),
            'reference': Vector3Stamped(vector=Vector3(0.0, 0.0, 15.5)),
        }
        node.samples = {name: (message, 10.004) for name, message in inputs.items()}
        node.publish_state = Mock()
        node.request = Mock()
        node.setpoint = Mock()
        with patch.object(bridge.rospy, 'get_time', return_value=10.004), patch.object(bridge.rospy, 'logerr'):
            node.update(10.0, 0.05)
        self.assertFalse(node.takeover.failed)
        node.setpoint.publish.assert_called_once()

    def test_takeover_produces_odometry_before_waiting_for_planner_stream(self):
        takeover = Takeover()
        self.assertEqual(takeover.update(1.0, 'MANUAL', False, True, False, False).action, 'configure')
        takeover.configured = True
        self.assertEqual(takeover.update(2.0, 'MANUAL', False, True, False, False).action, 'takeoff')
        self.assertEqual(takeover.update(3.0, 'AUTO.TAKEOFF', False, True, False, False).action, 'arm')
        self.assertFalse(takeover.update(4.0, 'AUTO.TAKEOFF', True, True, False, False).publish_odom)

        airborne = takeover.update(5.0, 'AUTO.TAKEOFF', True, True, True, False)
        self.assertTrue(airborne.publish_odom)
        self.assertFalse(airborne.publish_setpoint)
        self.assertTrue(takeover.update(5.1, 'AUTO.TAKEOFF', True, True, True, True).publish_setpoint)
        self.assertIsNone(takeover.update(6.05, 'AUTO.LOITER', True, True, True, True).action)
        self.assertEqual(takeover.update(6.3, 'AUTO.LOITER', True, True, True, True, handover_ready=True).action,
                         'offboard')
        self.assertTrue(takeover.update(6.4, 'OFFBOARD', True, True, True, True).publish_setpoint)

        stale = takeover.update(7.0, 'OFFBOARD', True, True, True, False)
        self.assertFalse(stale.publish_setpoint)
        self.assertTrue(stale.failure)
        self.assertFalse(takeover.update(7.1, 'OFFBOARD', True, True, True, True).publish_setpoint)

    def test_takeoff_primes_stream_before_the_handover_window(self):
        takeover = Takeover()
        takeover.configured = True
        takeover.update(14.2, 'AUTO.TAKEOFF', False, True, False, False)
        priming = takeover.update(18.1, 'AUTO.TAKEOFF', True, True, True, True, handover_ready=False)
        self.assertTrue(priming.publish_setpoint)
        self.assertIsNone(takeover.update(19.25, 'AUTO.TAKEOFF', True, True, True, True,
                                         handover_ready=False).action)
        at_height = takeover.update(19.35, 'AUTO.TAKEOFF', True, True, True, True, handover_ready=True)
        self.assertEqual(at_height.action, 'offboard')
        waiting_for_heartbeat = takeover.update(19.85, 'AUTO.LOITER', True, True, True, True,
                                                handover_ready=False)
        self.assertTrue(waiting_for_heartbeat.publish_setpoint)
        self.assertTrue(takeover.update(20.1, 'OFFBOARD', True, True, True, True).publish_setpoint)

    def test_disarming_after_takeoff_does_not_request_rearming(self):
        takeover = Takeover()
        takeover.configured = True
        takeover.update(1.0, 'AUTO.TAKEOFF', False, True, False, False)
        takeover.update(2.0, 'AUTO.TAKEOFF', True, True, False, False)
        disarmed = takeover.update(3.0, 'AUTO.TAKEOFF', False, True, False, False)
        self.assertTrue(disarmed.failure)
        self.assertIsNone(disarmed.action)


if __name__ == '__main__':
    unittest.main()
