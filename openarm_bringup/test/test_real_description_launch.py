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

"""Check that bringup passes the CAN arguments to real hardware."""

import os
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_pytest
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


@launch_pytest.fixture
def launch_description():
    launch_file = os.path.join(
        get_package_share_directory("openarm_bringup"),
        "launch", "openarm.bimanual.launch.py")
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                "use_fake_hardware": "false",
                "left_can_interface": "vcan_left",
                "right_can_interface": "vcan_right",
                "can_fd": "false",
            }.items(),
        ),
        launch_pytest.actions.ReadyToTest(),
    ])


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node("test_real_description_launch")
    yield node
    node.destroy_node()
    rclpy.shutdown()


def receive_robot_description(node):
    messages = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(
        String, "/robot_description", messages.append, qos)
    deadline = time.monotonic() + 60
    while not messages and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=1.0)
    assert messages, "No robot_description"
    return ET.fromstring(messages[0].data)


@pytest.mark.launch(fixture=launch_description)
def test_can_parameters(node):
    parameters = {}
    for system in receive_robot_description(node).iter("ros2_control"):
        hardware = system.find("hardware")
        parameters[system.get("name")] = {
            "plugin": hardware.findtext("plugin"),
            "can_interface": hardware.findtext("param[@name='can_interface']"),
            "can_fd": hardware.findtext("param[@name='can_fd']").lower(),
        }
    assert parameters == {
        "openarm_left_hardware_interface": {
            "plugin": "openarm_hardware/OpenArmHW",
            "can_interface": "vcan_left",
            "can_fd": "false",
        },
        "openarm_right_hardware_interface": {
            "plugin": "openarm_hardware/OpenArmHW",
            "can_interface": "vcan_right",
            "can_fd": "false",
        },
    }
