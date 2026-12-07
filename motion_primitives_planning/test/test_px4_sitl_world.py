from pathlib import Path
import math
import os
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import px4_sitl_world


class Px4WorldTest(unittest.TestCase):
    def test_front_depth_camera_has_requested_view_and_range(self):
        plane = ET.fromstring('<model name="suav1"><link name="base_link"/></model>')
        px4_sitl_world.add_front_depth_camera(plane)
        sensor = plane.find("link/sensor[@name='front_depth']")
        self.assertEqual(sensor.get('type'), 'depth')
        self.assertEqual([float(v) for v in sensor.findtext('pose').split()][3:], [0., 0., 0.])
        camera = sensor.find('camera')
        hfov = float(camera.findtext('horizontal_fov'))
        aspect = float(camera.findtext('image/width')) / float(camera.findtext('image/height'))
        vfov = 2 * math.atan(math.tan(hfov / 2) / aspect)
        self.assertAlmostEqual(math.degrees(hfov), 120.)
        self.assertAlmostEqual(math.degrees(vfov), 60.)
        self.assertEqual(float(camera.findtext('clip/far')), 200.)
        self.assertEqual(sensor.findtext('plugin/depthImageTopicName'), 'depth/image_raw')

    def test_high_speed_propulsion_replaces_stock_thrust_but_retains_shaft_drive(self):
        plane = ET.fromstring(
            '<model name="plane"><plugin name="puller" filename="libgazebo_motor_model.so">'
            '<jointName>rotor_puller_joint</jointName><motorConstant>8.54858e-06</motorConstant>'
            '<maxRotVelocity>3500</maxRotVelocity><rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>'
            '</plugin></model>')
        px4_sitl_world.set_high_speed_propulsion(plane)
        rotor = plane.find("plugin[@name='puller']")
        propeller = plane.find("plugin[@filename='libpx4_plane_propulsion.so']")
        self.assertEqual(float(rotor.findtext("motorConstant")), 0.0)
        self.assertEqual(rotor.findtext("maxRotVelocity"), "3500")
        self.assertEqual(propeller.findtext("joint_name"), rotor.findtext("jointName"))
        self.assertEqual(propeller.findtext("rotor_velocity_slowdown"), rotor.findtext("rotorVelocitySlowdownSim"))

    def test_empty_scene_keeps_runway_and_plane_without_loading_obstacles(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            empty = root / "worlds/empty.world"
            empty.parent.mkdir()
            empty.write_text('<sdf version="1.6"><world name="default">'
                             '<physics name="default_physics" type="ode"/>'
                             '<include><uri>model://asphalt_plane</uri></include>'
                             '</world></sdf>')
            plane = ET.fromstring('<model name="suav1"><pose>-240 0 0.246 0 0 0</pose></model>')
            output = root / "output.world"
            with patch.object(px4_sitl_world, "render_plane", return_value=plane):
                px4_sitl_world.generate_world(root, None, None, "empty", False, output)
            world = ET.parse(output).find("world")
            self.assertEqual([model.get("name") for model in world.findall("model")], ["suav1"])
            self.assertEqual(world.findtext("include/uri"), "model://asphalt_plane")

    def test_px4_startup_sets_ekf_predict_period_after_default_parameters(self):
        with tempfile.TemporaryDirectory() as temp:
            build = Path(temp)
            binary = build / "bin/px4"
            binary.parent.mkdir()
            binary.touch()
            init = build / "etc/init.d-posix"
            init.mkdir(parents=True)
            (init / "rcS").touch()
            (init / "px4-rc.params").write_text("predict_period=10000\n")
            with patch.dict(os.environ, {"ROS_LOG_DIR": str(build / "logs")}), \
                    patch.object(px4_sitl_world.os, "execve") as launch:
                px4_sitl_world.start_px4(build)
            _, args, env = launch.call_args.args
            workdir = Path(args[args.index("-w") + 1])
            (workdir / "etc").symlink_to(build / "etc")
            env["PATH"] += os.pathsep + str(init)
            result = subprocess.run(
                ["/bin/sh", "-c", 'param() {\n'
                 '    [ "$predict_period" = 10000 ] && [ "$2" = EKF2_PREDICT_US ] || return 1\n'
                 '    predict_period=$3\n'
                 '}; . px4-rc.params; test "$predict_period" = 8000'],
                env=env, cwd=workdir, capture_output=True, text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_high_speed_startup_applies_pitch_trim_only_to_that_profile(self):
        with tempfile.TemporaryDirectory() as temp:
            build = Path(temp)
            binary = build / "bin/px4"
            binary.parent.mkdir()
            binary.touch()
            init = build / "etc/init.d-posix"
            init.mkdir(parents=True)
            (init / "rcS").touch()
            log_env = {"ROS_LOG_DIR": str(build / "logs")}
            with patch.dict(os.environ, log_env), patch.object(px4_sitl_world.os, "execve") as launch:
                for profile in ("stock", "high_speed"):
                    with self.subTest(profile=profile):
                        px4_sitl_world.start_px4(build, profile)
                        _, args, _ = launch.call_args.args
                        settings = (Path(args[args.index("-w") + 1]) / "px4-rc.params").read_text()
                        trim_is_set = "param set FW_DTRIM_P_VMAX -0.17 fail || exit 1" in settings
                        self.assertEqual(trim_is_set, profile == "high_speed")

    def test_diagnostics_loads_world_plugin_for_the_rendered_plane(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            empty = root / "worlds/empty.world"
            empty.parent.mkdir()
            empty.write_text('<sdf version="1.6"><world name="default">'
                             '<physics name="default_physics" type="ode"/>'
                             '</world></sdf>')
            base = root / "base.world"
            base.write_text('<sdf version="1.6"><world name="default"/></sdf>')
            output = root / "output.world"
            plane = ET.fromstring('<model name="suav1"><pose>-240 0 0.246 0 0 0</pose></model>')
            with patch.object(px4_sitl_world, "render_plane", return_value=plane):
                px4_sitl_world.generate_world(root, base, root / "task.yaml", "full", False, output,
                                             flight_diagnostics=True)
                plugin = ET.parse(output).find("world/plugin[@name='px4_flight_diagnostics']")
                self.assertIsNotNone(plugin)
                self.assertEqual(plugin.get("filename"), "libpx4_flight_diagnostics.so")
                self.assertEqual(plugin.findtext("model_name"), plane.get("name"))

    def test_gazebo_view_follows_plane_by_default_and_supports_opt_out(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            empty = root / "worlds/empty.world"
            empty.parent.mkdir()
            empty.write_text('<sdf version="1.6"><world name="default">'
                             '<physics name="default_physics" type="ode"/>'
                             '</world></sdf>')
            base = root / "base.world"
            base.write_text('<sdf version="1.6"><world name="default"/></sdf>')
            output = root / "output.world"
            plane = ET.fromstring('<model name="suav1"><pose>-240 0 0.246 0 0 0</pose></model>')
            with patch.object(px4_sitl_world, "render_plane", return_value=plane):
                px4_sitl_world.generate_world(root, base, root / "task.yaml", "full", False, output)
                tracking = ET.parse(output).find("world/gui/camera/track_visual")
                self.assertIsNotNone(tracking)
                self.assertEqual(tracking.findtext("name"), plane.get("name"))
                self.assertEqual(tracking.findtext("static"), "true")
                self.assertEqual(tracking.findtext("use_model_frame"), "true")
                self.assertEqual(tracking.findtext("inherit_yaw"), "true")

                px4_sitl_world.generate_world(root, base, root / "task.yaml", "full", False, output,
                                             follow_plane=False)
                self.assertIsNone(ET.parse(output).find("world/gui/camera/track_visual"))

    def test_plane_preserves_native_tcp_bind_address(self):
        rendered = b"""<sdf version="1.6"><model name="plane">
          <pose>0 0 0.246 0 0 0</pose>
          <plugin name="mavlink_interface">
            <mavlink_addr>INADDR_ANY</mavlink_addr>
            <mavlink_tcp_port>4560</mavlink_tcp_port>
            <use_tcp>true</use_tcp>
          </plugin>
        </model></sdf>"""
        with patch.object(px4_sitl_world.subprocess, "check_output", return_value=rendered):
            plane = px4_sitl_world.render_plane(Path("/px4"))
        plugin = plane.find("plugin[@name='mavlink_interface']")
        self.assertEqual(plugin.findtext("mavlink_addr"), "INADDR_ANY")
        self.assertEqual(plugin.findtext("mavlink_tcp_port"), "4560")

    def test_camera_dependency_plugin_path_is_also_in_linker_path(self):
        with tempfile.TemporaryDirectory() as temp:
            build = Path(temp) / "build"
            plugins = build / "build_gazebo-classic"
            plugins.mkdir(parents=True)
            (plugins / "libgazebo_mavlink_interface.so").touch()
            with patch.object(px4_sitl_world.subprocess, "check_output",
                              side_effect=["/usr/lib/x86_64-linux-gnu", "/usr"]):
                environment = px4_sitl_world.gazebo_environment(Path(temp), build)
        expected = "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins"
        self.assertIn(expected, environment["GAZEBO_PLUGIN_PATH"].split(os.pathsep))
        self.assertIn(expected, environment["LD_LIBRARY_PATH"].split(os.pathsep))


if __name__ == "__main__":
    unittest.main()
