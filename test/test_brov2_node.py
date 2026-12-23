# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_brov2.
#
#    sas_robot_driver_brov2 is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_brov2 is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_brov2.  If not, see <https://www.gnu.org/licenses/>.
"""
Tests of the node, the launch files, config.yaml and the example, with a stand-in for MAVROS.

There is neither a vehicle nor a simulation. .agents/test_mavros.sh is a test with the real MAVROS.
"""

import contextlib
import math
import os
import random
import signal
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from mavros_msgs.msg import OverrideRCIn, State
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

from sas_common import rclcpp_init, rclcpp_Node, rclcpp_shutdown, rclcpp_spin_some
from sas_robot_driver import MODE_BLACKLIST_FLAG, Functionality, RobotDriverClient

# These are the topics of a real vehicle, so nothing of this may reach other computers or programs.
DOMAINS = {str(i) for i in range(1, 102)} - {os.environ.get("ROS_DOMAIN_ID")}
os.environ["ROS_DOMAIN_ID"] = random.choice(sorted(DOMAINS))
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

TIMEOUT = 60.0
PACKAGE = "sas_robot_driver_brov2"
EXECUTABLES = Path(get_package_prefix(PACKAGE)) / "lib" / PACKAGE
CONFIG = yaml.safe_load((Path(get_package_share_directory(PACKAGE)) / "config" / "config.yaml").read_text())
DEFAULT_NAMES = ("brov2_1", "brov2_heavy_1")  # Of the launch files

WRENCH = [8.0, -4.0, 6.0, 0.5, 0.2, -0.3]  # All thrusters turn
READY = {"connected": True, "armed": True}


class Mavros:
    """The parts of MAVROS that the driver uses, for a vehicle that is ready unless a test changes that."""

    def __init__(self):
        self.state = READY  # None if there are no messages about the state
        self.battery = None
        self.refusals = 0  # Refuse this number of requests, as MAVROS does while it does not know the parameters
        self.requests = 0
        self.parameters = {}
        self.overrides = []
        self.node = rclpy.create_node("mavros")
        self.node.create_service(SetParameters, "/mavros/param/set_parameters", self._set_parameters)
        self.node.create_subscription(OverrideRCIn, "/mavros/rc/override", self._override, 10)
        self.state_publisher = self.node.create_publisher(
            State, "/mavros/state", QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.battery_publisher = self.node.create_publisher(BatteryState, "/mavros/battery", qos_profile_sensor_data)
        self.node.create_timer(0.05, self._publish)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin)
        self.thread.start()

    def _spin(self):
        with contextlib.suppress(ExternalShutdownException):
            self.executor.spin()

    def _set_parameters(self, request, response):
        self.requests += 1
        accept = self.requests > self.refusals
        if accept:
            self.parameters |= {p.name: p.value.integer_value or p.value.double_value for p in request.parameters}
        response.results = [SetParametersResult(successful=accept) for _ in request.parameters]
        return response

    def _override(self, message):
        self.overrides.append(message.channels.tolist())

    def _publish(self):
        if self.state is not None:
            self.state_publisher.publish(State(**self.state))
        if self.battery is not None:
            self.battery_publisher.publish(BatteryState(**self.battery))

    def last_override(self):
        """The last message of a driver that has ended."""
        number = -1
        while number != len(self.overrides):
            number = len(self.overrides)
            time.sleep(0.3)
        return self.overrides[-1]

    def stop(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()


class Vehicle:
    """A vehicle of config.yaml, and what its parameters mean."""

    def __init__(self, name):
        self.name = name
        self.parameters = CONFIG[name]["ros__parameters"]
        self.has_curves = self.parameters["pwm_mapping"] == "bivariate"

    def channels(self, pwm):
        """The message for the PWM of each thruster. Other channels are not to be changed."""
        channels = [OverrideRCIn.CHAN_NOCHANGE] * 18
        for channel, value in zip(self.parameters["thruster_channels"], pwm, strict=True):
            channels[channel - 1] = round(value)
        return channels

    @property
    def neutral(self):
        return self.channels(self.parameters["thruster_neutral_pwm"])

    def curve(self, force, voltage):
        """The PWM of a thruster, before the limits and the deadbands."""
        if not self.has_curves:
            return 1500.0 + 8.0 * force
        powers = [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2), (3, 0), (2, 1), (1, 2), (0, 3), (4, 0), (3, 1),
                  (2, 2), (1, 3)]
        curve = self.parameters["fwd_thrust_curve_coeffs" if force > 0.0 else "rev_thrust_curve_coeffs"]
        return sum(c * force**i * voltage**j for c, (i, j) in zip(curve, powers, strict=True))

    def thrust(self, wrench, voltage=None):
        """The message for a wrench. All thrusters have to turn, and none may be at its limit."""
        allocation = np.array([self.parameters[f"tam.{axis}"] for axis in ("x", "y", "z", "rx", "ry", "rz")])
        forces = np.linalg.pinv(allocation) @ wrench
        assert min(abs(forces)) > 0.4
        pwm = [self.curve(force, voltage or self.parameters["batt_voltage"]) for force in forces]
        for value, neutral, low, high, deadband in zip(pwm, *(self.parameters[f"thruster_{x}_pwm"] for x in (
                "neutral", "min", "max", "deadband")), strict=True):
            assert low < value < high and (abs(value - neutral) > deadband or not self.has_curves)
        return self.channels(pwm)


class Program:
    """A program in its own process group, whose output is in a file."""

    def __init__(self, folder, *command):
        self.log = folder / f"{time.monotonic_ns()}.log"
        self.command = " ".join(str(x) for x in command)
        with self.log.open("w") as output:
            self.process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)

    def output(self):
        return self.log.read_text()

    def ctrl_c(self):
        """Press CTRL+C, and provide the exit code."""
        os.killpg(self.process.pid, signal.SIGINT)
        return self.process.wait(TIMEOUT)

    def stop(self):
        """Stop it if it still runs. The nodes of a killed program would still be there for the next test."""
        with contextlib.suppress(ProcessLookupError, subprocess.TimeoutExpired):
            os.killpg(self.process.pid, signal.SIGINT)
            self.process.wait(TIMEOUT / 4)
        with contextlib.suppress(ProcessLookupError):
            os.killpg(self.process.pid, signal.SIGKILL)
        self.process.wait()
        print(f"=== {self.command}\n{self.output()}")


@pytest.fixture(scope="module")
def ros():
    rclcpp_init()
    rclpy.init()
    yield
    rclpy.shutdown()
    rclcpp_shutdown()


@pytest.fixture
def mavros(ros):
    mavros = Mavros()
    yield mavros
    mavros.stop()


@pytest.fixture
def start(tmp_path):
    """Provide a function that starts a program that is stopped after the test."""
    programs = []

    def start(*command):
        programs.append(Program(tmp_path, *command))
        return programs[-1]

    yield start
    for program in programs:
        program.stop()


@pytest.fixture
def launch(start, ros):
    """Provide a function that launches the driver of a vehicle."""

    def launch(name):
        file = "brov2_heavy_launch.py" if "heavy" in name else "brov2_launch.py"
        return start("ros2", "launch", PACKAGE, file, *([] if name in DEFAULT_NAMES else [f"name:={name}"]))

    return launch


def wait_until(predicate, *programs, meanwhile=lambda: None):
    """Wait for something that happens while the programs run."""
    deadline = time.monotonic() + TIMEOUT
    while not predicate():
        for program in programs:
            assert program.process.poll() is None, f"It did not happen before the end.\n{program.output()}"
        assert time.monotonic() < deadline, "It did not happen."
        meanwhile()
        time.sleep(0.005)


class Controller:
    """Sends the wrench of a vehicle. The driver is ready when this is."""

    def __init__(self, name, driver):
        self.driver = driver
        self.node = rclcpp_Node(f"{name}_controller")
        self.client = RobotDriverClient(self.node, name, [MODE_BLACKLIST_FLAG.WATCHDOG_CONTROL])
        wait_until(lambda: self.client.is_enabled(Functionality.ForceControl), driver,
                   meanwhile=lambda: rclcpp_spin_some(self.node))

    def stop(self):
        """End the connection to the driver, because it accepts only one controller."""
        del self.client, self.node

    def send(self, wrench):
        self.client.send_target_joint_forces(np.array(wrench, dtype=float))
        rclcpp_spin_some(self.node)

    def send_until(self, predicate, wrench=WRENCH):
        """The driver stops if there is no wrench for some time, so send it all the time."""
        wait_until(predicate, self.driver, meanwhile=lambda: self.send(wrench))


@pytest.fixture
def control(ros):
    """Provide a function that waits for the driver of a vehicle and provides its controller."""
    controllers = []

    def control(name, driver):
        controllers.append(Controller(name, driver))
        return controllers[-1]

    yield control
    for controller in controllers:
        controller.stop()


@pytest.mark.parametrize("name", [name for name in CONFIG if Vehicle(name).has_curves])
def test_thrust_curves(name):
    """More force is more PWM, and the sign of the force is the direction of the thruster."""
    vehicle = Vehicle(name)
    limits = [vehicle.parameters[f"thruster_{x}_force"][0] for x in ("min", "max")]
    for voltage in np.arange(12.0, 18.1, 0.5):
        reverse = [vehicle.curve(force, voltage) for force in np.arange(limits[0], -0.3, 0.05)]
        forward = [vehicle.curve(force, voltage) for force in np.arange(0.4, limits[1], 0.05)]
        assert np.all(np.diff(reverse) > 0.0) and reverse[-1] < 1500.0
        assert np.all(np.diff(forward) > 0.0) and forward[0] > 1500.0


@pytest.mark.parametrize("name", CONFIG)
def test_wrench(launch, control, mavros, name):
    vehicle = Vehicle(name)
    parameters = vehicle.parameters
    driver = launch(name)
    controller = control(name, driver)
    expected = dict(zip(parameters["servo_function_params"], parameters["servo_function_values"], strict=True))
    if parameters["set_battery_voltage"]:
        expected["SIM_BATT_VOLTAGE"] = parameters["batt_voltage"]
    assert mavros.parameters == expected
    wait_until(lambda: mavros.overrides, driver)
    assert mavros.overrides == [vehicle.neutral]

    for wrench in (WRENCH, [-x for x in WRENCH]):
        thrust = vehicle.thrust(wrench)
        pwm = [thrust[channel - 1] for channel in parameters["thruster_channels"]]
        controller.send_until(lambda thrust=thrust: mavros.overrides[-1] == thrust, wrench)
        controller.send_until(lambda wrench=wrench: np.allclose(controller.client.get_joint_forces(), wrench), wrench)
        controller.send_until(lambda pwm=pwm: np.allclose(controller.client.get_joint_positions(), pwm, atol=0.51),
                              wrench)

    assert driver.ctrl_c() == 0
    assert "process has finished cleanly" in driver.output()
    assert mavros.last_override() == vehicle.neutral


def test_battery(launch, control, mavros):
    """The driver uses the voltage of the battery within the range of the curves, and ignores messages without one."""
    vehicle = Vehicle("brov2_1")
    controller = control(vehicle.name, launch(vehicle.name))
    controller.send_until(lambda: mavros.overrides[-1] == vehicle.thrust(WRENCH))
    for voltage, used in ((3.0, 12.0), (25.0, 18.0), (12.5, 12.5), (16.8, 16.8)):
        mavros.battery = {"present": True, "voltage": voltage}
        controller.send_until(lambda v=used: mavros.overrides[-1] == vehicle.thrust(WRENCH, v))
    for battery in ({"present": False, "voltage": 12.5}, {"present": True, "voltage": 0.0},
                    {"present": True, "voltage": math.nan}):
        mavros.battery = battery
        end = time.monotonic() + 0.3
        controller.send_until(lambda end=end: time.monotonic() > end)
        assert mavros.overrides[-1] == vehicle.thrust(WRENCH, 16.8)


@pytest.mark.parametrize("state", [READY | {"armed": False}, READY | {"connected": False}, None],
                         ids=["not armed", "not connected", "no messages"])
def test_neutral_unless_ready(launch, control, mavros, state):
    vehicle = Vehicle("brov2_1")
    controller = control(vehicle.name, launch(vehicle.name))
    for _ in range(2):
        mavros.state = READY
        controller.send_until(lambda: mavros.overrides[-1] == vehicle.thrust(WRENCH))
        mavros.state = state
        controller.send_until(lambda: mavros.overrides[-1] == vehicle.neutral)


@pytest.mark.parametrize("wrench", [None, [math.nan] * 6, [1.0] * 5], ids=["none", "not a number", "five numbers"])
def test_no_valid_wrench(launch, control, mavros, wrench):
    """The driver stops when the controller does not send a valid wrench any more."""
    vehicle = Vehicle("brov2_1")
    driver = launch(vehicle.name)
    controller = control(vehicle.name, driver)
    controller.send_until(lambda: mavros.overrides[-1] == vehicle.thrust(WRENCH))
    wait_until(lambda: driver.process.poll() is not None,
               meanwhile=lambda: None if wrench is None else controller.send(wrench))
    assert "The watchdog signal was lost" in driver.output()
    assert "process has finished cleanly" in driver.output()
    assert mavros.last_override() == vehicle.neutral
    assert all(channels in (vehicle.neutral, vehicle.thrust(WRENCH)) for channels in mavros.overrides)


def test_refused_parameters(launch, control, mavros):
    """MAVROS refuses parameters in its first seconds. Until it accepts them, the driver is not ready."""
    vehicle = Vehicle("brov2_1")
    mavros.refusals = 3
    driver = launch(vehicle.name)
    wait_until(lambda: mavros.requests == mavros.refusals, driver)
    assert "Robot initialized" not in driver.output()
    assert not mavros.overrides
    controller = control(vehicle.name, driver)
    assert "SERVO1_FUNCTION" in mavros.parameters
    controller.send_until(lambda: mavros.overrides[-1] == vehicle.thrust(WRENCH))


@pytest.mark.parametrize("connected", [None, False], ids=["no MAVROS", "MAVROS without a vehicle"])
def test_ctrl_c_while_connecting(launch, connected, request):
    mavros = None if connected is None else request.getfixturevalue("mavros")
    if mavros is not None:
        mavros.state = READY | {"connected": connected}
    driver = launch("brov2_1")
    wait_until(lambda: "Waiting for /mavros/param/set_parameters" in driver.output(), driver)
    time.sleep(0.5)
    assert driver.ctrl_c() == 0
    assert "process has finished cleanly" in driver.output()
    if mavros is not None:
        assert not mavros.overrides


@pytest.mark.parametrize("parameter", [
    name for name, value in CONFIG["brov2_1"]["ros__parameters"].items() if isinstance(value, list)])
def test_array_that_is_too_short(start, tmp_path, ros, parameter):
    parameters = CONFIG["brov2_1"]["ros__parameters"]
    config = {"brov2_1": {"ros__parameters": parameters | {parameter: parameters[parameter][:-1]}}}
    file = tmp_path / "config.yaml"
    file.write_text(yaml.safe_dump(config))
    node = start(EXECUTABLES / "sas_robot_driver_brov2_node", "--ros-args", "-r", "__node:=brov2_1",
                 "--params-file", file)
    assert node.process.wait(TIMEOUT) == 0
    assert "::Exception::" in node.output()


def test_example(launch, start, mavros):
    """Until the first motion, because the whole example needs almost a minute."""
    vehicle = Vehicle("brov2_1")
    driver = launch(vehicle.name)
    example = start("python3", "-u", EXECUTABLES / "driver_wrench_example.py", vehicle.name)
    wait_until(lambda: mavros.overrides and mavros.overrides[-1] != vehicle.neutral, driver, example)
    assert "Running: Forward" in example.output()
    example.ctrl_c()
    assert "Interrupted by user" in example.output()
    assert "Final zero wrench sent." in example.output()
    assert mavros.last_override() == vehicle.neutral
