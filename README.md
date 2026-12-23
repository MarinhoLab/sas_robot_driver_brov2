# sas_robot_driver_brov2

> [!TIP]
> More information about the SmartArmStack is available in https://smartarmstack.github.io/.

The SAS driver can be tested with the [Blue](https://github.com/Robotic-Decision-Making-Lab/blue) simulation environment for the BlueROV2 and BlueROV2 Heavy.

> [!IMPORTANT]
> Use the same ROS 2 distribution for SAS and Blue (Jazzy).
> The containers run separately and communicate through ROS 2, so they must also
> use the same `ROS_DOMAIN_ID` (default: `0`) and host networking
> (`network_mode: host`).
 
### 1. Launch the simulation

Follow the [Blue documentation](https://robotic-decision-making-lab.github.io/blue/) to set up and start the appropriate Blue container.
 
Inside the Blue container, launch the desired vehicle:
 
```bash
env -u LIBGL_ALWAYS_SOFTWARE \
    GZ_IP=127.0.0.1 \
    ros2 launch blue_bringup <model>.launch.yaml use_sim:=true
```
 
Replace `<model>` with `bluerov2` or `bluerov2_heavy`.
 
### 2. Launch the SAS driver

From the directory containing the SAS Docker Compose file, start the SAS container:

```bash
docker compose up -d --build
```
Enter the SAS container: 

```bash
docker compose exec sas bash
```

Then launch the driver for the simulated vehicle:

```bash
ros2 launch sas_robot_driver_brov2 <model>_launch.py name:=<model>_sim_1
```

Replace `<model>` with `brov2` or `brov2_heavy`.

The name of the node selects its parameters in `config/config.yaml`. The thrusters of the simulated vehicles are not
arranged like those of the real ones, so with the default name, which is for the real vehicle, the simulated one does not
follow the commands.

> [!NOTE]
> MAVROS provides the ROS 2 interface to ArduSub. To verify that this communication is active, run:
>
> ```bash
> ros2 topic echo /mavros/state --once
> ```
Confirm that the output contains: `connected: true` and `armed: true`

The simulated vehicle starts disarmed, and then it does not move. If the output says `armed: false`, arm it:

```bash
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```

> [!CAUTION]
> This enables the thrusters. Do not run it while MAVROS is connected to a real vehicle.

 
### 3. Test the driver
 
Run the wrench testing script:
 
```bash
ros2 run sas_robot_driver_brov2 driver_wrench_example.py brov2_sim_1
```

The argument is the name of the driver's node, so it is `brov2_heavy_sim_1` for the simulated heavy vehicle. Without it,
the script connects to `brov2_1`, the real vehicle.

> [!IMPORTANT]
> The driver stops, with the thrusters at neutral, when it gets no wrench for 0.2 s. It sends the watchdog signal itself,
> so create the `RobotDriverClient` with `MODE_BLACKLIST_FLAG.WATCHDOG_CONTROL`, as in the script. If somebody else can
> send that signal too, the driver ends.

Onboard camera of the simulated BlueROV2 while `driver_wrench_example.py` runs (shown at 3x speed).

![BlueROV2 simulation driven by the SAS driver](media/brov2_wrench_sim.gif)

## ROS 2 Nodes & Parameters

### Node: `sas_robot_driver_brov2_node`

| Property        | Value                                                                                                                                                                                                             |
|-----------------|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| **Executable**  | `sas_robot_driver_brov2_node`                                                                                                                                                                                     |
| **Description** | Reads all parameters, instantiates `sas::RobotDriverBrov2` and runs it with `sas::RobotDriverROS`. A 6D wrench set as the joint torques is allocated to the thrusters and sent as PWM through MAVROS RC override. |

#### Parameters

All parameters except `state_topic` and `battery_topic` are **mandatory** and read with `sas::get_ros_parameter(...)`. If one is missing, the node throws and fails to start.
The per-thruster arrays must all have the same length, equal to the number of thrusters.

| Parameter                                               | Type               | Purpose                                                                 |
|---------------------------------------------------------|--------------------|-------------------------------------------------------------------------|
| `rc_override_topic`                                     | string             | Topic to which the RC override is published (e.g. `mavros/rc/override`) |
| `param_service_name`                                    | string             | MAVROS parameter service (e.g. `/mavros/param/set_parameters`)          |
| `state_topic`                                           | string             | Topic of the state of MAVROS. Optional, `/mavros/state` by default. The driver only starts when it says that the vehicle is connected |
| `battery_topic`                                         | string             | Topic for `use_battery_telemetry`. Optional, `/mavros/battery` by default |
| `pwm_mapping`                                           | string             | `linear`, or `bivariate` for the thrust curves                          |
| `batt_voltage`                                          | double             | Bus (battery) voltage. The thrust curves use at least 12 V and at most 18 V |
| `use_battery_telemetry`                                 | bool               | With `bivariate`, use the voltage in `battery_topic` when there is one |
| `set_battery_voltage`                                   | bool               | Set `batt_voltage` in the simulation (`SIM_BATT_VOLTAGE`)               |
| `thread_sampling_time_sec`                              | double             | Sampling period of the control-loop thread                              |
| `thruster_channels`                                     | array of int       | RC channel (1-based) of each thruster                                   |
| `thruster_neutral_pwm`                                  | array of int       | PWM sent when each thruster is stopped                                  |
| `thruster_min_pwm` / `thruster_max_pwm`                 | array of double    | PWM limits of each thruster                                             |
| `thruster_min_force` / `thruster_max_force`             | array of double    | Force limits of each thruster                                           |
| `thruster_deadband_pwm`                                 | array of double    | PWM deadband of each thruster                                           |
| `servo_function_params`                                 | array of string    | ArduSub parameter of each thruster (e.g. `SERVO1_FUNCTION`)             |
| `servo_function_values`                                 | array of int       | Value set for each servo function (`1` is RC passthrough)               |
| `fwd_thrust_curve_coeffs` / `rev_thrust_curve_coeffs`   | array of 14 doubles | Thrust curve coefficients for 12 V to 18 V, only with `bivariate`      |
| `tam.x`, `tam.y`, `tam.z`, `tam.rx`, `tam.ry`, `tam.rz` | array of double    | Rows of the 6 x N thruster allocation matrix                            |
