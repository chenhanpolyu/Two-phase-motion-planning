#!/usr/bin/env python3
"""Launch the existing PX4 Plane SITL build in a ROS 1 Gazebo Classic world."""

import argparse
from copy import deepcopy
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml


MODEL_NAME = "suav1"
RUNWAY_X = -240.0
SMOKE_OBSTACLE_NAME = "px4_smoke_obstacle"


def set_text(element, tag, text):
    child = element.find(tag)
    if child is None:
        child = ET.SubElement(element, tag)
    child.text = text


def simulator_paths(px4_dir):
    source = px4_dir / "Tools/simulation/gazebo-classic/sitl_gazebo-classic"
    build = px4_dir / "build/px4_sitl_default"
    return source, build


def render_plane(source):
    template = source / "models/plane/plane.sdf.jinja"
    # --stdout makes the upstream generator read-only even if the PX4 tree has a
    # separately generated plane.sdf.
    rendered_sdf = subprocess.check_output(
        [sys.executable, str(source / "scripts/jinja_gen.py"), "--stdout",
         str(template), str(source)],
    )
    plane = ET.fromstring(rendered_sdf).find("model")
    plane.set("name", MODEL_NAME)
    pose = plane.find("pose")
    pose_values = pose.text.split()
    pose_values[0] = str(RUNWAY_X)
    pose.text = " ".join(pose_values)
    # Preserve the stock INADDR_ANY listener. The Classic TCP path applies
    # htonl to addresses already parsed into network byte order by inet_addr.
    return plane


def set_high_speed_propulsion(plane):
    rotor = plane.find("plugin[@name='puller'][@filename='libgazebo_motor_model.so']")
    if rotor is None:
        raise ValueError("The PX4 Plane model has no stock puller motor to drive the propeller")
    joint = rotor.findtext("jointName")
    slowdown = rotor.findtext("rotorVelocitySlowdownSim")
    if not joint or not slowdown:
        raise ValueError("The PX4 Plane puller motor is missing its joint or velocity slowdown")
    set_text(rotor, "motorConstant", "0")
    propeller = ET.SubElement(plane, "plugin", name="px4_plane_propulsion",
                              filename="libpx4_plane_propulsion.so")
    set_text(propeller, "joint_name", joint)
    set_text(propeller, "rotor_velocity_slowdown", slowdown)
    # The Plane's estimated level-flight drag is ~7.4 N at 72 m/s TAS.
    # Match that force at 2100 rad/s (0.6 throttle) with a 100 m/s pitch speed.
    set_text(propeller, "static_thrust_coefficient", "6.0e-6")
    set_text(propeller, "effective_pitch", "0.2992")
    set_text(propeller, "torque_per_thrust", "0.01")


def smoke_obstacle(base_world, task_config):
    task = yaml.safe_load(task_config.read_text())
    config = task["static_obstacles"]["obs1"]
    obstacle = deepcopy(base_world.find("model[@name='static_obs1']"))
    obstacle.set("name", SMOKE_OBSTACLE_NAME)
    height = config.get("height", task["static_obstacles"]["height"])
    z = config.get("z", height / 2)
    set_text(obstacle, "pose", f"{config['x']} {config['y']} {z} 0 0 0")
    for kind in ("visual", "collision"):
        geometry = obstacle.find(f"link/{kind}/geometry/cylinder")
        set_text(geometry, "radius", str(config["r"]))
        set_text(geometry, "length", str(height))
    return obstacle


def set_follow_camera(world, plane):
    gui = world.find("gui")
    if gui is None:
        gui = ET.SubElement(world, "gui")
    camera = gui.find("camera")
    if camera is None:
        camera = ET.SubElement(gui, "camera", name="user_camera")

    distance, height = 10, 4
    x, y, z = map(float, plane.findtext("pose").split()[:3])
    set_text(camera, "pose", f"{x - distance} {y} {z + height} 0 {math.atan2(height, distance)} 0")
    track = camera.find("track_visual")
    if track is None:
        track = ET.SubElement(camera, "track_visual")
    set_text(track, "name", plane.get("name"))
    set_text(track, "static", "true")
    set_text(track, "use_model_frame", "true")
    set_text(track, "inherit_yaw", "true")
    set_text(track, "xyz", f"{-distance} 0 {height}")


def add_front_depth_camera(plane):
    # Square pixels and a 3:1 image give a 60 degree vertical FOV at 120 degrees horizontally.
    sensor = ET.fromstring("""
      <sensor name="front_depth" type="depth">
        <pose>0.60 0 0.03 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>15</update_rate>
        <camera>
          <horizontal_fov>2.0943951023931953</horizontal_fov>
          <image><width>600</width><height>200</height><format>R8G8B8</format></image>
          <clip><near>0.15</near><far>200.0</far></clip>
        </camera>
        <plugin name="front_depth_ros" filename="libgazebo_ros_openni_kinect.so">
          <robotNamespace>/suav1</robotNamespace>
          <cameraName>front_depth</cameraName>
          <frameName>suav1/front_depth_optical_frame</frameName>
          <imageTopicName>rgb/image_raw</imageTopicName>
          <cameraInfoTopicName>rgb/camera_info</cameraInfoTopicName>
          <depthImageTopicName>depth/image_raw</depthImageTopicName>
          <depthImageCameraInfoTopicName>depth/camera_info</depthImageCameraInfoTopicName>
          <pointCloudTopicName>depth/points_optical</pointCloudTopicName>
          <pointCloudCutoff>0.15</pointCloudCutoff>
          <pointCloudCutoffMax>200.0</pointCloudCutoffMax>
          <hackBaseline>0.0</hackBaseline>
        </plugin>
      </sensor>
    """)
    plane.find("link[@name='base_link']").append(sensor)


def generate_world(source, base_world_path, task_config, scene, camera, output, *,
                   follow_plane=True, flight_diagnostics=False, propulsion="stock", depth_camera=False):
    native = ET.parse(source / "worlds/empty.world")
    native.getroot().set("version", "1.6")
    world = native.find("world")
    # The upstream empty world includes the Plane runway and tuned ODE settings.
    physics = world.find("physics[@name='default_physics']")
    for tag in ("gravity", "magnetic_field"):
        setting = physics.find(tag)
        if setting is not None:
            physics.remove(setting)
            world.append(setting)
    set_text(world, "gravity", "0 0 -9.8066")
    set_text(physics, "real_time_update_rate", "250")
    set_text(physics, "max_step_size", "0.004")
    for include in world.findall("include"):
        if include.findtext("uri") == "model://asphalt_plane":
            set_text(include, "pose", f"{RUNWAY_X} 0 0 0 0 0")

    base_world = ET.parse(base_world_path).find("world") if scene != "empty" or camera else None
    if scene == "smoke":
        world.append(smoke_obstacle(base_world, task_config))
    elif scene == "full":
        for model in base_world.findall("model"):
            if model.get("name") not in ("ground_plane", MODEL_NAME):
                world.append(model)

    plane = render_plane(source)
    if propulsion == "high_speed":
        set_high_speed_propulsion(plane)
    if camera:
        original = base_world.find(f"model[@name='{MODEL_NAME}']")
        sensor = deepcopy(original.find("link/sensor[@name='front_camera']"))
        set_text(sensor, "pose", "0.4 0 0.02 0 0 0")
        plane.find("link[@name='base_link']").append(sensor)
    if depth_camera:
        add_front_depth_camera(plane)
    world.append(plane)
    if follow_plane:
        set_follow_camera(world, plane)
    if flight_diagnostics:
        diagnostics = ET.SubElement(world, "plugin", name="px4_flight_diagnostics",
                                    filename="libpx4_flight_diagnostics.so")
        set_text(diagnostics, "model_name", plane.get("name"))
    native.write(output, encoding="utf-8", xml_declaration=True)


def prepend_paths(env, name, *paths):
    values = [str(path) for path in paths]
    if env.get(name):
        values.append(env[name])
    env[name] = os.pathsep.join(values)


def gazebo_environment(source, build):
    plugins = build / "build_gazebo-classic"
    if not (plugins / "libgazebo_mavlink_interface.so").is_file():
        raise FileNotFoundError(f"Build the PX4 Gazebo Classic targets first: {plugins}")
    libdir = subprocess.check_output(
        ["pkg-config", "--variable=libdir", "gazebo"], text=True).strip()
    prefix = subprocess.check_output(
        ["pkg-config", "--variable=prefix", "gazebo"], text=True).strip()
    env = os.environ.copy()
    gazebo_plugins = Path(libdir) / "gazebo-11/plugins"
    prepend_paths(env, "GAZEBO_PLUGIN_PATH", plugins, gazebo_plugins)
    prepend_paths(env, "LD_LIBRARY_PATH", plugins, gazebo_plugins)
    prepend_paths(env, "GAZEBO_MODEL_PATH", source / "models", Path(prefix) / "share/gazebo-11/models")
    prepend_paths(env, "GAZEBO_RESOURCE_PATH", Path(prefix) / "share/gazebo-11")
    return env


def start_px4(build, propulsion="stock"):
    binary = build / "bin/px4"
    if not binary.is_file() or not (build / "etc/init.d-posix/rcS").is_file():
        raise FileNotFoundError(f"Build px4_sitl_default first: {build}")
    log_dir = Path(os.environ.get("ROS_LOG_DIR") or (
        Path(os.environ.get("ROS_HOME", str(Path.home() / ".ros"))) / "log"))
    log_dir.mkdir(parents=True, exist_ok=True)
    workdir = Path(tempfile.mkdtemp(prefix="px4-plane-", dir=log_dir.resolve()))
    # PX4 sources this hook after the airframe defaults and before starting EKF2.
    params = (
        '. "${R}etc/init.d-posix/px4-rc.params"\n'
        "param set EKF2_PREDICT_US 8000 fail || exit 1\n")
    if propulsion == "high_speed":
        # Let PX4's airspeed-based attitude gains scale during the high-speed test.
        params += "param set FW_AIRSPD_MAX 80 fail || exit 1\n"
        # Near 70 m/s CAS this adds about -0.14 to the stock -0.15 pitch trim,
        # close to the simulated Plane's level-flight elevator requirement.
        params += "param set FW_DTRIM_P_VMAX -0.17 fail || exit 1\n"
    (workdir / "px4-rc.params").write_text(params)
    env = os.environ.copy()
    env.pop("PX4_SYS_AUTOSTART", None)
    env["PX4_SIM_MODEL"] = "gazebo-classic_plane"
    env["PX4_SIMULATOR"] = "gazebo-classic"
    env["PX4_SIM_HOSTNAME"] = "127.0.0.1"
    prepend_paths(env, "PATH", workdir)
    print(f"PX4 Plane SITL run directory: {workdir}", flush=True)
    os.execve(binary, [str(binary), "-d", "-w", str(workdir), str(build / "etc")], env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("generate", "gazebo", "gui", "px4"))
    parser.add_argument("--px4-dir", type=Path, required=True)
    parser.add_argument("--base-world", type=Path)
    parser.add_argument("--task-config", type=Path)
    parser.add_argument("--scene", choices=("full", "smoke", "empty"), default="full")
    parser.add_argument("--propulsion", choices=("stock", "high_speed"), default="stock")
    parser.add_argument("--camera", action="store_true")
    parser.add_argument("--depth-camera", action="store_true", help="add the forward depth camera")
    parser.add_argument("--no-follow-plane", dest="follow_plane", action="store_false",
                        help="leave the Gazebo GUI camera in its default view")
    parser.add_argument("--flight-diagnostics", action="store_true",
                        help="publish aircraft ground truth and Gazebo contacts for recording")
    parser.add_argument("--output", type=Path)
    # Relay roslaunch's remappings only to the Gazebo ROS API process.
    ros_args = [arg for arg in sys.argv[1:] if ":=" in arg]
    args = parser.parse_args([arg for arg in sys.argv[1:] if ":=" not in arg])
    source, build = simulator_paths(args.px4_dir.expanduser().resolve())
    if args.action == "px4":
        start_px4(build, args.propulsion)
    if args.action == "gui":
        os.execvpe("gzclient", ["gzclient"], gazebo_environment(source, build))
    if (args.scene != "empty" or args.camera) and args.base_world is None:
        parser.error("--base-world is required for the obstacle scenes or camera")
    if args.scene == "smoke" and args.task_config is None:
        parser.error("--task-config is required for the smoke scene")
    if args.action == "generate":
        if args.output is None:
            parser.error("--output is required for generate")
        generate_world(source, args.base_world, args.task_config, args.scene, args.camera, args.output,
                       follow_plane=args.follow_plane, flight_diagnostics=args.flight_diagnostics,
                       propulsion=args.propulsion, depth_camera=args.depth_camera)
        return 0

    env = gazebo_environment(source, build)
    ros_api_plugin = subprocess.check_output(
        ["catkin_find", "--first-only", "libgazebo_ros_api_plugin.so"], text=True).strip()
    if not ros_api_plugin:
        raise FileNotFoundError("libgazebo_ros_api_plugin.so is unavailable in the sourced ROS workspace")
    project_plugins = []
    if args.flight_diagnostics:
        project_plugins.append("libpx4_flight_diagnostics.so")
    if args.propulsion == "high_speed":
        project_plugins.append("libpx4_plane_propulsion.so")
    for name in project_plugins:
        plugin = subprocess.check_output(["catkin_find", "--first-only", name], text=True).strip()
        if not plugin:
            raise FileNotFoundError(f"Build the catkin workspace to load {name}")
        prepend_paths(env, "GAZEBO_PLUGIN_PATH", Path(plugin).parent)
    with tempfile.TemporaryDirectory(prefix="px4-obstacle-world-") as temp:
        world = Path(temp) / "obstacles.world"
        generate_world(source, args.base_world, args.task_config, args.scene, args.camera, world,
                       follow_plane=args.follow_plane, flight_diagnostics=args.flight_diagnostics,
                       propulsion=args.propulsion, depth_camera=args.depth_camera)
        return subprocess.call(
            ["gzserver", "-e", "ode", "-s", ros_api_plugin, str(world), *ros_args], env=env)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
