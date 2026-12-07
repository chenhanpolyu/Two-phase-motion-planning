# Two-Phase Motion Planning for Fixed-Wing UAVs

A ROS 1 research workspace for fixed-wing UAV motion planning in cluttered environments. The current simulation demo uses a receding-horizon library of **3D motion primitives** to select collision-checked flight commands, with matching obstacle geometry in **Gazebo Classic** and **RViz**.

The repository retains the original ROSplane/MAVROS files and all scene presets developed during the 3D experiments. The quick start below uses the bundled `simple-airplane` simulator and the `motion_primitives_planning` package.

## Simulation demo

The animation shows the fixed-wing UAV navigating the 3D obstacle field, with RViz on the left and Gazebo on the right.

![Animated 3D motion-planning demo in RViz and Gazebo](docs/images/demo.gif)

## Scene overview

![Updated obstacle field with six added pillars and measured flight comparison](docs/images/full-area-obstacle-field.png)

The solid green line is the measured flight after adding six pillars directly on the previous flight path; the dashed gray line is the previous flight. Labels 226–231 identify the new pillars. All existing obstacles and all eight target waypoints remain unchanged.

## Features

- Up to **203 candidate primitives per target airspeed** with 29 heading samples × 7 altitude layers.
- Model-based trajectory rollouts with climb, descent, turning, and actuator response.
- Collision checks for finite-height upright cylinders, spheres, oriented horizontal cylinders, and predicted moving obstacles.
- One launch file starts Gazebo, RViz, the planner, and dynamic-obstacle synchronization.
- A fixed nose camera streams live video in RViz's lower-left panel.
- **Blue static obstacles** and **red dynamic obstacles** in both interfaces. Green lines show candidate trajectories.
- Scene observers that verify vertical passages and obstacle motion without commanding the aircraft.

The default full-area scene contains **231 upright cylinders, 8 horizontal cylinders, and 12 moving cylinders**. Obstacles cover a rectangle spanning **X = −130 to 530 m** and **Y = −330 to 200 m**, including areas outside the flight route. The eight horizontal cylinders are 120 m long; the first has a 20 m diameter and the others have 16 m diameters.

Pillars 226–231 were added on the previously measured flight path to break up the open corridor. They comprise three 58 m pillars and three lower pillars measuring 18.5, 20.5, and 30.5 m. In the updated validation flight, the UAV flew over pillar 226 and passed laterally around pillars 227–231. The original 225 upright cylinders, eight horizontal cylinders, twelve moving obstacles, and all waypoint coordinates and altitudes are unchanged.

## Tested environment

| Component | Tested version |
| --- | --- |
| Operating system | Ubuntu 20.04.6 LTS |
| ROS | ROS 1 Noetic |
| Simulator | Gazebo Classic 11.15.1 |
| Visualization | RViz for ROS Noetic |
| Python | Python 3 with PyYAML |

These launch files target ROS 1 and Gazebo Classic. ROS 2 and the newer Gazebo simulator are not covered by this setup.

## Build

Start with an installed ROS Noetic environment. Install the demo dependencies:

```bash
sudo apt update
sudo apt install -y build-essential git python3-yaml \
  ros-noetic-catkin ros-noetic-gazebo-ros-pkgs \
  ros-noetic-robot-state-publisher ros-noetic-xacro \
  ros-noetic-rviz ros-noetic-tf ros-noetic-tf2-ros \
  ros-noetic-message-filters ros-noetic-rostest
```

Clone the repository **inside the `src` directory of a catkin workspace**:

```bash
mkdir -p ~/two_phase_ws/src
cd ~/two_phase_ws/src
git clone https://github.com/chenhanpolyu/Two-phase-motion-planning.git

source /opt/ros/noetic/setup.bash
cd ~/two_phase_ws
catkin_make -j2 \
  -DCATKIN_WHITELIST_PACKAGES="motion_primitives_planning;simple_airplane_plugins;simple_airplane_gazebo;simple_airplane_description"
source devel/setup.bash
```

This whitelist builds the four packages used by the bundled `simple-airplane` demos. For the PX4 demos, use the expanded whitelist below. The retained `rosplane/` integration separately requires ROSflight.

The planner enables `-O2` for the default single-configuration build when no build type is specified. Explicit Debug/Release settings remain under your control. This matters when running the large obstacle field.

## Run the full-area scene

In a terminal sourced for the workspace you just built:

```bash
source ~/two_phase_ws/devel/setup.bash
roslaunch motion_primitives_planning motion_primitives_3d_horizontal.launch
```

1. Wait for Gazebo and RViz to open.
2. Click **Play** in Gazebo. The simulation starts paused by default.
3. Observe the UAV turn, climb, and descend through the course. The red obstacles move in both Gazebo and RViz.
4. Press **Ctrl+C in the launch terminal** to stop the complete session. Wait for its child processes to exit before starting another scene.

## Preserved scene presets

Each entry below is a complete Gazebo + RViz launch. Stop the previous session before switching presets.

| Preset | Launch file | Static geometry | Moving obstacles |
| --- | --- | --- | ---: |
| Original layout | `motion_primitives_original.launch` | 12 upright cylinders | 3 |
| Vertical-avoidance validation | `motion_primitives_3d_validation.launch` | 38 upright cylinders | 0 |
| Complex 3D course | `motion_primitives_3d_complex.launch` | 58 upright cylinders | 3 |
| Floating-sphere experiment | `motion_primitives_3d_spheres_original.launch` | 12 upright cylinders + 3 spheres | 3 |
| Three long horizontal cylinders | `motion_primitives_3d_horizontal_thin.launch` | 12 upright cylinders + 3 horizontal cylinders, 220 m long | 3 |
| Eight thick horizontal cylinders | `motion_primitives_3d_horizontal_eight.launch` | 12 upright cylinders + 8 horizontal cylinders, 120 m long | 3 |
| Dense route corridor | `motion_primitives_3d_horizontal_corridor.launch` | 94 upright cylinders + 8 horizontal cylinders | 3 |
| **Full-area obstacle field — default** | **`motion_primitives_3d_horizontal.launch`** | **231 upright cylinders + 8 horizontal cylinders** | **12** |

For example:

```bash
roslaunch motion_primitives_planning motion_primitives_3d_horizontal_eight.launch
```

The original layout is preserved as a scene and uses the current 3D planner. The sphere experiment is retained for comparison: a sphere permits lateral detours, while a long horizontal cylinder makes vertical passage easier to demonstrate.

**Compatibility alias:** `motion_primitives_3d_spheres.launch` still opens the default full-area horizontal-cylinder scene, matching the previous workflow. Use `motion_primitives_3d_spheres_original.launch` to load the actual spheres.

## PX4 and MAVROS simulation

### Build the simulation dependencies

Install ROS Noetic MAVROS and its GeographicLib datasets. The example assumes a binary ROS installation in `/opt/ros/noetic`. [PX4 ROS 1 MAVROS installation guide](https://px4.gitbook.io/px4-user-guide/robotics/ros/ros1/mavros_installation)

```bash
sudo apt install -y pkg-config python3-jinja2 python3-numpy \
  ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-rosbag
sudo bash /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
```

The launch files use the PX4 v1.14 Gazebo Classic **Standard Plane**. The development checkout is based on `v1.14.3`. Install the PX4 build dependencies before compiling the Plane target. Use the existing checkout if you have already built it. [PX4 Ubuntu build setup](https://docs.px4.io/v1.14/en/dev_setup/dev_env_linux_ubuntu) · [Gazebo Classic Plane target](https://docs.px4.io/v1.14/en/sim_gazebo_classic/gazebo_vehicles#plane-fixed-wing)

```bash
git clone --recursive --branch v1.14.3 https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
cd ~/PX4-Autopilot
bash Tools/setup/ubuntu.sh --no-nuttx
DONT_RUN=1 make px4_sitl gazebo-classic_plane
```

Build the project, including the bundled MAVROS launch package and the Gazebo plugins for high-speed propulsion and flight diagnostics.

```bash
source /opt/ros/noetic/setup.bash
cd ~/two_phase_ws
catkin_make -j2 \
  -DCATKIN_WHITELIST_PACKAGES="motion_primitives_planning;simple_airplane_plugins;simple_airplane_gazebo;simple_airplane_description;mavros_launch"
source devel/setup.bash
```

The demos start PX4 SITL and Gazebo automatically. Pass `px4_dir:=/path/to/PX4-Autopilot` if your checkout is elsewhere. Run one launch at a time and use **Ctrl+C** to stop it before switching demos.

### Map-based avoidance

This mode checks trajectories against obstacle geometry from the scene configuration. `scene:=smoke` uses a single cylinder. `scene:=full` uses the full-area course.

The cruise reference comes from `motion_primitive/V` in [mp.yaml](motion_primitives_planning/launch/config/mp.yaml), which currently ships at 60 m/s. For the stock propulsion example, set `V: 15.5` in that file before launching. For high-speed propulsion, set the desired cruise reference in the same file. The high-speed launch uses the bundled response calibration to interpolate the prediction model over 10–60 m/s CAS.

```bash
source ~/two_phase_ws/devel/setup.bash

# Stock propulsion, single-obstacle check
roslaunch motion_primitives_planning motion_primitives_px4.launch scene:=smoke propulsion:=stock

# High-speed propulsion, full obstacle field
roslaunch motion_primitives_planning motion_primitives_px4.launch scene:=full propulsion:=high_speed
```

Both propulsion profiles support both scenes. The Gazebo GUI starts in a chase view of `suav1`. Set `follow_plane:=false` for the free camera or `gui:=false rviz:=false` to run without the displays.

The Plane takes off under PX4 runway control and then enters Offboard. The bridge aligns PX4's estimated position with the runway origin and shares the flight envelope with the planner. It sends attitude and throttle setpoints at 20 Hz from the planner's roll, flight-path angle, and airspeed references.

The PX4 planner ranks candidates by cost and checks them in that order for sufficient clearance. It generates deceleration candidates when the normal batch misses the clearance threshold. If both batches miss it, it takes the highest-clearance collision-free candidate. See [mp.yaml](motion_primitives_planning/launch/config/mp.yaml) for the planning rate, sample counts, horizon, clearance, and speed adjustment settings.

The single-obstacle verifier checks for a lateral bypass, adequate clearance and approach to the goal during armed Offboard flight. Read its result once it finishes.

```bash
rosparam get /suav1/verify_px4_avoidance/passed
rosparam get /suav1/verify_px4_avoidance/summary
```

The full-area scene uses `/suav1/verify_horizontal_avoidance` for the same result parameter names. The validators observe the simulated flight independently of the planner.

### Depth-camera avoidance

The dedicated entry point uses high-speed propulsion. The default scenario is the single cylinder at a target of 30 m/s CAS. Use `scene:=full` to fly the full field and `airspeed` to set the target, which overrides `V` in `mp.yaml`.

```bash
# Single obstacle at 30 m/s CAS
roslaunch motion_primitives_planning motion_primitives_px4_depth.launch

# Full-area scene at 40 m/s CAS
roslaunch motion_primitives_planning motion_primitives_px4_depth.launch scene:=full airspeed:=40
```

Gazebo's forward-facing sensor produces 600 × 200 depth images at 15 Hz in simulation time, with a 120° horizontal and 60° vertical field of view and a 200 m effective range. RViz can display the processed body-frame cloud on `/suav1/front_depth/points_body`. The planner transforms the candidate segments into the aircraft frame at capture time for collision checking. Each fresh cloud with an available capture pose triggers a planning update. `replan_frequency` applies to map-based runs only.

Sampling, clearance and flight-envelope settings still come from [mp.yaml](motion_primitives_planning/launch/config/mp.yaml). Its commented `depth_cloud` block lists the optional point-cloud processing settings. The camera itself is configured by `add_front_depth_camera()` in [px4_sitl_world.py](motion_primitives_planning/scripts/px4_sitl_world.py).

### Level-flight and calibration tests

The following headless launches run in an empty world. The first measures stable level-flight airspeed at about 60 m altitude using the allowed throttle ceiling of `min(0.6, FW_THR_MAX)`. Read `Full-throttle level-flight result` in the terminal for the mean CAS, range and throttle.

```bash
roslaunch motion_primitives_planning px4_level_flight_test.launch propulsion:=high_speed

# Roll and flight-path angle steps at 30 m/s CAS
roslaunch motion_primitives_planning px4_level_flight_test.launch response_test:=true response_speed:=30

# Two repeated deceleration steps from 40 to 30 m/s CAS
roslaunch motion_primitives_planning px4_level_flight_test.launch deceleration_test:=true \
  response_speed:=40 deceleration_speed:=30
```

The step tests record `px4_response_*.bag` under `ROS_HOME` (normally `~/.ros`) and report completion in the launch terminal. For batch calibration, run one sweep at a time from a sourced workspace.

```bash
planner_pkg="$(rospack find motion_primitives_planning)"

# Fit roll and flight-path response at 10, 20, 30, 40, 50 and 60 m/s CAS
bash "$planner_pkg/scripts/run_px4_response_sweep.sh"

# Fit 30 → 20, 40 → 30, 50 → 40 and 60 → 50 m/s CAS reductions
bash "$planner_pkg/scripts/run_px4_deceleration_sweep.sh"
```

Both sweeps use the default `~/PX4-Autopilot` checkout and accept an optional recording directory as their first argument. The response sweep updates [px4_response_calibration.yaml](motion_primitives_planning/launch/config/px4_response_calibration.yaml) after all six speed tests are fitted. The deceleration sweep writes `deceleration_calibration.yaml` into its recording directory for analysis. The planner's deceleration sampling step is configured by `deceleration_delta` in `mp.yaml`.

### Avoidance flight recordings

Both PX4 avoidance launches save a diagnostic bag named `px4_flight_*.bag` in `ROS_HOME` (normally `~/.ros`). Each run records the selected prediction, planner and MAVROS references, estimated and Gazebo aircraft motion, PX4 mode, and Gazebo contacts involving the aircraft. Gazebo contacts include both collision geometry names and contact points. The selected path header matches the reference timestamp, and each path point is stamped with its predicted simulation time. An empty path marks a planning cycle with no safe selection. Depth runs also record depth images, camera intrinsics and static TF.

Stop the launch with Ctrl+C after the event to finalize the bag. Use `record_flight:=false` to disable recording.

## Configuration and world generation

| Location | Purpose |
| --- | --- |
| `motion_primitives_planning/launch/config/mp.yaml` | Primitive sampling, flight-model parameters, limits, and cost weights |
| `motion_primitives_planning/launch/config/task*.yaml` | Obstacle dimensions/motion, waypoints, and scene-validation settings |
| `simple-airplane/simple_airplane_gazebo/worlds/` | Gazebo worlds matching the scene configurations |
| `motion_primitives_planning/scripts/generate_*.py` | Deterministic world-generation utilities |
| `motion_primitives_planning/src/motion_primitives.h` | Planning, prediction, collision checks, and visualization |

Positions and dimensions are in meters. Waypoint `h` is altitude. An upright cylinder uses `r`, `height`, and optional center height `z`; without `z`, its center is at half its height. A horizontal cylinder uses `x`, `y`, `z`, `r`, `length`, and `axis_yaw` in **degrees**. Circular dynamic obstacles use `center`, orbit `radius`, and `angular_velocity` in **radians per second**.

Keep each task configuration and its Gazebo world together. After changing static geometry in the full-area task, regenerate its world:

```bash
planner_pkg="$(rospack find motion_primitives_planning)"
gazebo_pkg="$(rospack find simple_airplane_gazebo)"
python3 "$planner_pkg/scripts/generate_horizontal_world.py" \
  --base-world "$gazebo_pkg/worlds/obs.world" \
  --task-config "$planner_pkg/launch/config/task_3d_horizontal.yaml" \
  --output "$gazebo_pkg/worlds/horizontal_obstacles.world"
```

Use the corresponding preset configuration and output filename when regenerating an archived horizontal scene. The sphere and vertical-course generators expose the same `--base-world`, `--task-config`, and `--output` arguments. Moving models are created and positioned by `gazebo_dynamic_obstacles.py` from the planner's published markers; their motion is not integrated independently in Gazebo.

The horizontal-world generator preserves the original twelve Gazebo columns and adds later columns from the task file. Those original Gazebo columns use their saved geometry, while the task configuration contains conservative planning radii. If editing an original column, update the base world as well as its planning configuration.

Changes to `.cpp` or `.h` files require rebuilding and restarting the nodes. YAML, launch, RViz, and world-file changes require restarting the relevant session; world geometry must also be regenerated when its source configuration changes.

## Validation

Build and run the geometry/model test suite:

```bash
cd ~/two_phase_ws
source devel/setup.bash
catkin_make motion_primitives_3d_test -j2
rostest motion_primitives_planning motion_primitives_3d.test
```

The suite covers 3D sampling, finite obstacle geometry, oriented cylinders, depth-frame synchronization, trajectory collision checks, visualization, and vertical avoidance behavior.

Horizontal-cylinder presets enable a read-only observer by default. After playback has completed the validation route, inspect:

```bash
rosparam get /suav1/verify_horizontal_avoidance/passed
rosparam get /suav1/verify_horizontal_avoidance/summary
```

The `passed` parameter is created when validation finishes; it is absent while the run is still pending. The observer checks that all configured horizontal cylinders are crossed vertically away from their ends, both upward and downward passages occur, moving obstacles are observed moving, and the final target is approached within the configured tolerances. Set `verify:=false` on a validation preset to disable its observer.

In the development environment, the updated full-area scene completed its validation in approximately **95 simulated seconds**, with **12 moving obstacles synchronized** and an observed planning publication rate of approximately **8.3 Hz** with both graphical interfaces disabled. These measurements describe that run; timing depends on hardware, rendering load, and configuration. All eight horizontal-cylinder passages passed, and the recorded flight cleared all six added pillars. A comparison of the configurations and generated worlds confirmed that every pre-existing obstacle and target remained unchanged. See the [updated validation measurements](docs/validation/full-area-route-blockers.json). The checks use the **odometry point with configured obstacle margins**, not the full aircraft mesh or wingspan.

![Measured vertical passages through eight horizontal cylinders after adding pillars 226–231](docs/images/horizontal-cylinder-validation.png)

## Simulator interface

The planner and bundled flight plugin share a custom message convention:

- `/suav1/cmd_vel` uses `geometry_msgs/Twist`, with `linear.x` carrying the roll command, `linear.y` the angle-of-attack command, and `linear.z` the thrust command. These fields are **not Cartesian velocity commands**.
- `/suav1/odom` publishes pose and simulator state. Its twist fields encode airspeed, flight-path angle, heading, thrust, and heading rate rather than a standard Cartesian velocity vector.
- `/suav1/obs`, `/suav1/traj`, and `/suav1/goal` publish the obstacle, candidate-trajectory, and active-goal markers used by RViz.

Keep the planner and simulator plugin together when adapting this interface to another controller.

## Troubleshooting

- **“Launch file not found”:** source the intended workspace's `devel/setup.bash`, then check `rospack find motion_primitives_planning`. Running from a `src` directory alone does not select a ROS workspace.
- **Nothing moves in the bundled `simple-airplane` scenes:** click Gazebo's Play button or launch with `paused:=false`. The PX4 demos start playback automatically and wait for PX4 telemetry and takeoff readiness.
- **Unexpected scene or duplicated aircraft:** stop the previous launch completely, then start one combined scene. The supplied worlds already contain `suav1`.
- **Obstacle changes appear only in RViz:** regenerate the matching static world and restart. Confirm that the dynamic-obstacle bridge is running for moving models.
- **Slow large scenes:** use the default optimized build or an explicit Release build; try `gui:=false rviz:=false` to separate planning cost from rendering cost.

## Repository layout and attribution

This fork is based on [HKPolyU-UAV/Two-phase-motion-planning](https://github.com/HKPolyU-UAV/Two-phase-motion-planning).

```text
motion_primitives_planning/   Planner, scene configurations, validators, and tests
simple-airplane/              Bundled simulator packages, meshes, plugin, and worlds
rosplane/                     Retained earlier ROSplane integration
mavros_launch/                Retained earlier MAVROS launch files
docs/images/                  Scene and validation figures
docs/validation/              Recorded validation measurements
```
