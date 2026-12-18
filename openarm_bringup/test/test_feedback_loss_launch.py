# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Start bringup on fake motors and silence some of them.

openarm_hardware must stop the arm whose motors went silent, lower it
by fading kp out and disable its motors, while the other arm keeps
running.
"""

import os
import socket
import struct
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_pytest
import pytest
import rclpy
import yaml

INTERFACES = {"left": "vcan_left", "right": "vcan_right"}
CAN_FRAME = struct.Struct("=IB3x8s")
CONFIG_ID = 0x7FF
DISABLE = bytes([0xFF] * 7 + [0xFD])
ENABLE = bytes([0xFF] * 7 + [0xFC])


class FakeMotors:
    """Damiao motors 0x01-0x08 that answer every command with a state.

    The state is always position 0 and no fault. Only what
    openarm_hardware needs is emulated.
    """

    def __init__(self, interface):
        self.silent = set()
        # (time, kp) of the MIT commands to motor 0x01 while recording.
        # Recording only then keeps this thread fast enough to answer.
        self.recording = False
        self.kp = []
        self.disabled = {}  # motor ID -> time of the last disable
        self._socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW,
                                     socket.CAN_RAW)
        self._socket.settimeout(0.1)
        self._socket.bind((interface,))
        self._running = True
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def close(self):
        self._running = False
        self._thread.join()
        self._socket.close()

    def _serve(self):
        while self._running:
            try:
                can_id, _, data = CAN_FRAME.unpack(self._socket.recv(16))
            except socket.timeout:
                continue
            now = time.monotonic()
            if can_id == CONFIG_ID:
                # Refresh, parameter read or write: the motor ID is in
                # D[0:2].
                motor_id = data[0] | (data[1] << 8)
            else:
                motor_id = can_id
                if data == DISABLE:
                    self.disabled[motor_id] = now
                elif data != ENABLE and motor_id == 0x01 and self.recording:
                    # MIT control: kp is 12 bits in D[3:5] over 0-500.
                    kp = ((data[3] & 0x0F) << 8 | data[4]) * 500 / 4095
                    self.kp.append((now, kp))
            if not 0x01 <= motor_id <= 0x08 or motor_id in self.silent:
                continue
            # Enabled, position 0, velocity 0, torque 0 and 25 degrees.
            state = bytes([0x10 | motor_id, 0x80, 0x00, 0x80, 0x08, 0x00,
                           25, 25])
            self._socket.send(CAN_FRAME.pack(motor_id + 0x10, 8, state))


@pytest.fixture
def motors():
    def delete_interfaces():
        for interface in INTERFACES.values():
            subprocess.run(["ip", "link", "delete", interface],
                           stderr=subprocess.DEVNULL)

    delete_interfaces()
    for interface in INTERFACES.values():
        if subprocess.run(["ip", "link", "add", interface, "type", "vcan"],
                          stderr=subprocess.DEVNULL).returncode != 0:
            delete_interfaces()
            pytest.skip("vcan isn't available: run as root with the vcan "
                        "kernel module")
        subprocess.run(["ip", "link", "set", interface, "up"], check=True)
    motors = {arm: FakeMotors(interface)
              for arm, interface in INTERFACES.items()}
    yield motors
    for fake_motors in motors.values():
        fake_motors.close()
    delete_interfaces()


@launch_pytest.fixture
def launch_description(motors, tmp_path):
    package = get_package_share_directory("openarm_bringup")
    launch_file = os.path.join(package, "launch", "openarm.bimanual.launch.py")
    # The fake motors are Python: 750 Hz, the default, is more than they can
    # answer within FEEDBACK_TIMEOUT. The report used 150 Hz.
    with open(os.path.join(package, "config", "controllers",
                           "openarm_bimanual_controllers.yaml")) as file:
        controllers = yaml.safe_load(file)
    controllers["/**/controller_manager"]["ros__parameters"]["update_rate"] = 150
    controllers_file = tmp_path / "controllers.yaml"
    controllers_file.write_text(yaml.safe_dump(controllers))
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                "hardware_type": "real",
                "left_can_interface": INTERFACES["left"],
                "right_can_interface": INTERFACES["right"],
                "can_fd": "false",
                # An absolute path replaces the package's directory.
                "controllers_file": str(controllers_file),
                "use_rviz": "false",
            }.items(),
        ),
        launch_pytest.actions.ReadyToTest(),
    ])


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node("test_feedback_loss_launch")
    yield node
    node.destroy_node()
    rclpy.shutdown()


def active_controllers(node):
    client = node.create_client(ListControllers,
                                "/controller_manager/list_controllers")
    if not client.wait_for_service(timeout_sec=1.0):
        return set()
    future = client.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    if not future.result():
        return set()
    return {controller.name
            for controller in future.result().controller
            if controller.state == "active"}


def wait_for(condition, message, timeout=120):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.5)
    pytest.fail(message)


@pytest.mark.launch(fixture=launch_description)
def test_release_after_feedback_loss(node, motors):
    wait_for(lambda: "right_joint_trajectory_controller"
             in active_controllers(node),
             "Controllers aren't active")

    # The wrist and the gripper of the right arm, as in
    # https://github.com/enactic/openarm_can/issues/182 .
    left, right = motors["left"], motors["right"]
    left.recording = right.recording = True
    lost = time.monotonic()
    right.silent = {0x05, 0x06, 0x07, 0x08}
    wait_for(lambda: 0x01 in right.disabled, "The right arm isn't disabled",
             timeout=30)
    stopped = time.monotonic()
    left.recording = right.recording = False

    # kp of joint 1 fades from its usual 70 to 0 before the disable.
    kp = [value for _, value in right.kp]
    assert kp[0] == pytest.approx(70, abs=1)
    assert kp[-1] == pytest.approx(0, abs=1)
    assert kp == sorted(kp, reverse=True)
    assert right.disabled[0x01] - lost > 2.5

    # The control loop keeps commanding the left arm during the fade.
    times = [lost] + [at for at, _ in left.kp] + [stopped]
    assert max(b - a for a, b in zip(times, times[1:])) < 0.5

    controllers = active_controllers(node)
    assert "right_joint_trajectory_controller" not in controllers
    assert "right_joint_state_broadcaster" not in controllers
    assert "left_joint_trajectory_controller" in controllers
    # The left arm's broadcaster keeps running.
    assert "left_joint_state_broadcaster" in controllers
