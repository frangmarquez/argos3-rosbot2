# argos3-rosbot2

An [ARGoS](https://www.argos-sim.info/) plugin for the [Husarion ROSbot 2](https://husarion.com/manuals/rosbot/)
(ROSbot 2R and 2 PRO; the original ROSbot 2 with one XML attribute). It adds:

- the `rosbot2` robot entity, with a `dynamics2d` physics model and a 3D model built from Husarion's own meshes;
- the `rosbot2_lidar` sensor: the 360° LiDAR, like a ROS `sensor_msgs/LaserScan`;
- the `rosbot2_tof` sensor: the four VL53L0X range sensors, like the ROS `sensor_msgs/Range` topics.

The wheels use ARGoS's generic `differential_steering` actuator and sensor, and the pose
uses the generic `positioning` sensor.

![A ROSbot 2R in the ARGoS window, with its RPLIDAR A2 and Orbbec Astra](docs/views/rosbot2-front-left.png)

`docs/views/` shows it from eight sides and from above.

Tested with ARGoS 3.0.0-beta59, GCC 11 and Qt 6 on Ubuntu 22.04.

## Build, test, install

```sh
cmake -S . -B build
cmake --build build -j
(cd build && ctest)             # 8 headless scenarios, under a second
sudo cmake --install build      # into ARGoS's own prefix, where argos3 finds plugins
```

To use the plugin without installing it, run `export ARGOS_PLUGIN_PATH=$PWD/build` first. Then
`argos3 -q rosbot2`, `argos3 -q rosbot2_lidar` and `argos3 -q rosbot2_tof` print the full XML
reference. Without Qt-OpenGL, the plugin still builds, but the robot is not drawn in the ARGoS window.

The example puts four robots in a walled arena, where they avoid obstacles with their LiDAR. It is
written in Lua, so it needs no build:

```sh
cd examples && argos3 -c rosbot2_avoidance.argos
```

![The example after 15 simulated seconds, seen from above](docs/rosbot2-example.png)

## Use

```xml
<controllers>
  <my_controller id="ctrl" library="...">
    <actuators>
      <differential_steering implementation="default" />
    </actuators>
    <sensors>
      <positioning implementation="default" />
      <rosbot2_lidar implementation="default" />
      <rosbot2_tof implementation="default" />
    </sensors>
    <params />
  </my_controller>
</controllers>
<arena ...>
  <rosbot2 id="rb0">
    <body position="0,0,0" orientation="0,0,0" />
    <controller config="ctrl" />
  </rosbot2>
</arena>
<physics_engines>
  <dynamics2d id="dyn2d" />
</physics_engines>
```

Units are SI and axes follow ROS REP 103 (x forward, y left, z up). Wheel speeds are in cm/s, as
for every ARGoS robot. Ranges are what the real ROSbot 2R publishes, rather than ROS REP 117:
- **LiDAR:** `+inf` when no echo returns, whether nothing is within `range_max` or something is
  closer than `range_min` (Slamtec's `sllidar_ros2` driver);
- **ToF:** `NaN` when nothing is within `range_min`..`range_max` (Husarion's firmware).

| | C++ (link the controller with `argos3plugin_simulator_rosbot2`) | Lua |
|---|---|---|
| LiDAR | `GetSensor<CCI_ROSbot2LidarSensor>("rosbot2_lidar")`: `GetRanges()`, `GetAngleMin()`, `GetAngleIncrement()`, `GetRangeMin()`, `GetRangeMax()` | `robot.rosbot2_lidar.ranges`, `.angle_min`, `.angle_increment`, `.range_min`, `.range_max` |
| ToF | `GetSensor<CCI_ROSbot2ToFSensor>("rosbot2_tof")`: `GetReadings()`, a `{Label, Range}` list | `robot.rosbot2_tof.fl`, `.fr`, `.rl`, `.rr` |

Beam `i` points at `angle_min + i * angle_increment`, counter-clockwise, with `angle_min = -pi`.
So `ranges[ranges.size() / 2]` is straight ahead in C++, and `ranges[#ranges // 2 + 1]` in Lua.

To drive with a ROS-style `cmd_vel` of `v` (m/s) and `w` (rad/s), set the wheel speeds as follows,
where `b = 0.253 m` is the `WheelAxisLength` the `differential_steering` sensor reports. The robot
then limits the command as Husarion's controller does (see below), and the sensor reports the
speeds the wheels actually had.

```
left  = 100 * (v - w * b / 2)   [cm/s]
right = 100 * (v + w * b / 2)   [cm/s]
```

Sensor attributes:

- **`rosbot2_lidar`**:
  - `samples` (default 1600);
  - `range_min` and `range_max` (0.2 and 12 m);
  - `noise_std_dev` (0 m; Husarion's Gazebo model uses 0.05);
  - `show_rays` (false).
- **`rosbot2_tof`**:
  - `range_min` and `range_max` (0.01 and 0.9 m, the firmware's);
  - `noise_std_dev` (0 m; Gazebo uses 0.005);
  - `show_rays`.

The LiDAR defaults match the ROSbot 2R:

| Robot | LiDAR | `rosbot2_lidar` attributes |
|---|---|---|
| ROSbot 2 (2.0, 2.1) | RPLIDAR A2, 8 m [MAN] | `range_max="8"` |
| ROSbot 2R | RPLIDAR A2M12, 12 m [MAN, HCD] | defaults |
| ROSbot 2 PRO | RPLIDAR A3, 25 m [MAN, HCD] | `range_max="25"` |

## What is simulated, and from where

The ROSbot is a four-wheel skid-steer robot. It is simulated as a differential drive with the
effective wheel separation Husarion's own ROS controller uses, so commands map to the same motion.

| Quantity | Value | Source |
|---|---|---|
| Wheel radius | 0.0425 m | URDF |
| Wheelbase × track | 0.106 × 0.192 m | URDF |
| Effective wheel separation | 0.186 m × 1.36 = 0.253 m | CTRL |
| Speed limits | 1.0 m/s and 3.14 rad/s, and 1.0 m/s per wheel | MAN, CTRL |
| Acceleration limits | 1.0 m/s² and 4.0 rad/s², applied every 0.01 s physics sub-step, as the controller does 100 times a second. Reaching 1 m/s takes 1 s and 0.5 m | CTRL |
| Odometry | the `differential_steering` sensor reports each wheel's mean speed over the step, so speed times step is exactly the distance covered: no drift or slip | |
| Mass | 2.84 kg, with camera and LiDAR | MAN |
| Collision footprint | 0.197 × 0.228 m, chassis length × outer width of the wheels | URDF |
| Height | 0.216 m, ROSbot 2R with camera, so other robots' LiDARs see it | MAN |
| Drive force and torque limits | 26.8 N and 2.57 N·m: four motors of 2.9 kg·cm stall torque, at the wheel radius | MAN |
| LiDAR | origin 0.02 m ahead of the centre, scan plane 0.134 m above the floor | URDF, HCD |
| ToF sensors | at (±0.0926, ±0.05) m, 0.054–0.058 m high, pointing 12.5° outwards [URDF]. Each reads the closest object in a cone of 0.26 rad (17 beams), 0.01–0.9 m, all four refreshed every 0.2 s | URDF, FW |
| LiDAR beams | 1600 per scan, every simulation step (10 Hz at the usual 10 ticks per second) | MAN |

Sources, read on 2026-12-15:

- **URDF**: [husarion/rosbot_ros](https://github.com/husarion/rosbot_ros), tag `humble` (fe7ad11), `rosbot_description/urdf/rosbot/`
- **CTRL**: same tag, `rosbot_controller/config/rosbot/controllers.yaml`
- **HCD**: [husarion/husarion_components_description](https://github.com/husarion/husarion_components_description), branch `ros2` (bfe264c), `urdf/slamtec_rplidar.urdf.xacro`
- **MAN**: the [ROSbot manual](https://husarion.com/manuals/rosbot/), Specification and Components
- **FW**: [husarion/rosbot_ros2_firmware](https://github.com/husarion/rosbot_ros2_firmware), `main` (2f0351a), `src/ranges.cpp` and `src/microros.cpp`
- **DRV**: [Slamtec/sllidar_ros2](https://github.com/Slamtec/sllidar_ros2), `main` (3430009), `src/sllidar_node.cpp`

The three ROSbot 2 versions differ by under 1 cm in size; the model uses the URDF chassis.

The 3D model is converted from Husarion's meshes of the ROSbot 2R (URDF) and of the RPLIDAR A2 and
Orbbec Astra (HCD), which are under the Apache License 2.0 (`LICENSES/Apache-2.0.txt`), by
`tools/convert_meshes.py`. `tools/render_views.py BUILD_DIR` re-renders the pictures in `docs/`.

Noise is off by default: odometry and the positioning sensor are exact, as are the ranges, unless
`noise_std_dev` is set.

**Not simulated:**
- the IMU, the RGB-D camera, the LEDs and the battery;
- wheel slip beyond what the effective separation captures, and odometry drift;
- the controller's `cmd_vel_timeout` (it stops a robot that gets no command for 0.5 s): ARGoS
  actuators keep the last command;
- the floor: the ToF cones' lower beams would reach it beyond about 0.4 m, but ARGoS floors
  have no geometry;
- the robot's own camera mount in its LiDAR scan: the real scan sees it behind the LiDAR, which
  Husarion filters out;
- the 3D physics engine.

The LiDAR scans once per simulation tick: at the usual 10 ticks per second, that is the
real 10 Hz. Robots are placed from the XML (`<rosbot2>` or `<distribute>`); loop functions
cannot create them in code yet.
