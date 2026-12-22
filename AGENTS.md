# AGENTS.md

Guidance for AI agents and contributors working in this repository.

## What this is

`sas_robot_driver_brov2` is a ROS 2 (jazzy) `ament_cmake` package from the
[SmartArmStack](https://smartarmstack.github.io/) project. It implements the
`sas_core` `RobotDriver` interface for the BlueROV2 and BlueROV2 Heavy. The
vehicle is treated as a 6-DOF "robot": the driver consumes a target wrench
(`set_target_joint_torques`, 6D), maps it through the thruster allocation
matrix (TAM) to per-thruster forces, converts forces to PWM using the thrust
curves, and publishes `mavros_msgs/OverrideRCIn` on the RC override topic
(through `realtime_tools`). Joint-position commands are not supported.

## Repository layout

- `include/sas_robot_driver_brov2/`
  - `sas_robot_driver_brov2.hpp` - `sas::RobotDriverBrov2` and its configuration structs
  - `driver_thruster_mapping.hpp` - thruster force to PWM mapping
- `src/` - `sas_robot_driver_brov2.cpp`, `driver_thruster_mapping.cpp`, and the
  node entry point `sas_robot_driver_brov2_node.cpp` (declares the ROS parameters)
- `config/config.yaml` - all parameters (TAM, PWM limits, thrust curves, MAVROS topics) of the real and the simulated vehicles
- `launch/` - `brov2_launch.py` and `brov2_heavy_launch.py`; the argument `name` selects the parameters
- `test/` - tests with a stand-in for MAVROS (see "Build, run, verify")
- `scripts/driver_wrench_example.py` - example that sends wrenches through the SAS client
- `docker/` - Dockerfile and compose file (host networking, same `ROS_DOMAIN_ID` as Blue)
- `.agents/` - helper scripts for agents: `launch_blue.sh`, `record.py`, `make_gif.sh` (see "Re-creating the simulation video"), `fake_fcu.py`, `mavros_wrench_test.py`, `test_mavros.sh` (see "Headless MAVROS integration test")
- `media/` - README assets (`brov2_wrench_sim.gif`)

## Dependencies

`rclcpp`, `sas_core`, `sas_common`, `sas_robot_driver`, `mavros_msgs`,
`realtime_tools`, `eigen`. Keep `package.xml` and `CMakeLists.txt` in sync when
changing them, since `build_ros2.sh` in
[smart_arm_stack_ROS2](https://github.com/SmartArmStack/smart_arm_stack_ROS2)
generates the `.deb` from `package.xml` through bloom.

## Build, run, verify

Build inside a SAS jazzy workspace with `colcon build` and run the tests with
`colcon test`. They need neither a vehicle nor a simulation. The CI does the
same, and repeats the tests with sanitizers:

```bash
docker compose -f docker/compose.test.yml up --build --abort-on-container-failure
```

To see a vehicle move, run the simulation as described in the `README.md`.

## Documentation

There is no local `Doxyfile`. API documentation is built by
[sas_devel](https://github.com/MarinhoLab/sas_devel), which includes this
repository as a submodule. Keep Doxygen comments (`@file`, `@brief`) on public
headers and use only Doxygen-compatible markdown in `README.md`.

## Headless MAVROS integration test

Without Blue/Gazebo: `.agents/test_mavros.sh` runs the driver against a real
MAVROS and `.agents/fake_fcu.py`, a pymavlink MAVLink peer that answers the
parameter fetch, echoes `PARAM_SET`, logs every `RC_CHANNELS_OVERRIDE` and
streams `SERVO_OUTPUT_RAW`. The driver starts alongside MAVROS on purpose, so
the test exercises the `param/set_parameters` retry against MAVROS' ~10 s
post-connect parameter fetch. Run from the package root inside the SAS
container (installs `ros-jazzy-mavros` + `pymavlink` if missing):

```bash
bash .agents/test_mavros.sh          # or: bash .agents/test_mavros.sh brov2_heavy_1
```

`.agents/mavros_wrench_test.py` steps the wrench zero → forward → zero and
checks (exit code + PASS/FAIL lines): the SERVOx_FUNCTION `PARAM_SET`s reach
the FCU, the override stream runs at the configured thread rate (no
`RealtimePublisher` starvation), and the PWM change lands at the FCU within
100 ms of the step. The pieces can also be driven individually; see the
headers of each script.

## Re-creating the simulation video

Records the onboard camera of the simulated BlueROV2 (Blue, headless) while `scripts/driver_wrench_example.py`
drives it through the SAS driver. Validated on Apple Silicon with Docker Desktop, where Blue runs emulated (amd64),
so the sim only publishes about 5 fps.

### 1. Start Blue headless

```bash
docker pull --platform linux/amd64 ghcr.io/robotic-decision-making-lab/blue:jazzy-desktop
docker run -d --name blue-sim --platform linux/amd64 --network host --ipc host \
  -e ROS_DOMAIN_ID=0 -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  ghcr.io/robotic-decision-making-lab/blue:jazzy-desktop tail -f /dev/null

# Run Gazebo as a server only, with software rendering (no GUI/X server needed)
docker exec blue-sim bash -lc 'sed -i "s|-v 4 -r|-s --headless-rendering -v 3 -r|" \
  /home/ubuntu/ws_blue/install/ardusub_bringup/share/ardusub_bringup/launch/sitl.launch.yaml'

# The PATH/plugin variables are only set in ~/.bashrc, so .agents/launch_blue.sh exports them
# (pass bluerov2_heavy as its argument for the heavy vehicle)
docker cp .agents/launch_blue.sh blue-sim:/tmp/launch_blue.sh
docker exec -d blue-sim bash -lc 'bash /tmp/launch_blue.sh'
```

Wait about 2 minutes, then check that `ros2 topic echo /mavros/state --once` (inside `blue-sim`) shows `connected: true`.

> [!WARNING]
> Gazebo downloads the `Sun` and `Coast Water` models from Fuel at startup. If `/tmp/blue.log` shows
> `REST response code: 502` (or `Unable to find uri`), Fuel was down. Run `docker restart blue-sim` and launch again.

### 2. Start the SAS driver and arm the vehicle

```bash
cd docker
docker compose up -d
docker compose exec -d sas bash -lc 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; \
  ros2 launch sas_robot_driver_brov2 brov2_launch.py name:=brov2_sim_1 > /tmp/sas.log 2>&1'

# The vehicle starts disarmed; it ignores RC overrides until armed
docker exec blue-sim bash -lc 'source /opt/ros/jazzy/setup.bash; \
  ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"'
```

### 3. Record the camera

`.agents/record.py` subscribes to `/camera/image_raw` and writes an mp4 using OpenCV (already in the Blue image).
Usage: `python3 record.py <out.mp4> <seconds>`.

Copy the recorder into the container, start it, then run the wrench test (it takes about two minutes).
The script needs the name of the driver's node (`brov2_heavy_sim_1` for the heavy vehicle):

```bash
docker cp .agents/record.py blue-sim:/tmp/record.py
docker exec -d blue-sim bash -lc 'source /opt/ros/jazzy/setup.bash; python3 /tmp/record.py /tmp/wrench.mp4 125 > /tmp/rec.log 2>&1'

cd docker
docker compose exec -T sas bash -lc 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; \
  ros2 run sas_robot_driver_brov2 driver_wrench_example.py brov2_sim_1'
```

The `.mp4` is only finalized when the recorder exits, so wait for `/tmp/rec.log` to print `frames <N>`
before copying it out with `docker cp blue-sim:/tmp/wrench.mp4 .`.

### 4. Encode

The sim runs slower than real time, so `.agents/make_gif.sh` retimes the frames to the achieved frame rate
(`N` frames over the recording duration, e.g. 682 frames over 125 s is 5.46 fps), then bakes the README GIF
(`media/brov2_wrench_sim.gif`, 3x speed to keep it small) with the host `ffmpeg`:

```bash
.agents/make_gif.sh wrench.mp4 <N> 125
```

Check a few frames (for example with `ffmpeg -ss 5 -i brov2_wrench_sim.mp4 -frames:v 1 f.png`) to make sure the
scene is rendered and changes over time. The camera sits at the water surface, so the view is sky and seabed.

### 5. Clean up

```bash
(cd docker && docker compose down)
docker rm -f blue-sim
```

Only the final GIF is committed; do not commit the intermediate `.mp4` files.
