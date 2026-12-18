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

"""Start bringup with mock hardware and check its controllers and RViz."""

import os
import time

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_pytest
import pytest
import rclpy

CONTROLLERS = {
    "left_joint_state_broadcaster",
    "right_joint_state_broadcaster",
    "left_joint_trajectory_controller",
    "right_joint_trajectory_controller",
    "left_gripper_controller",
    "right_gripper_controller",
}


@launch_pytest.fixture
def launch_description(arm_type, arm_prefix, use_rviz):
    launch_file = os.path.join(
        get_package_share_directory("openarm_bringup"),
        "launch", "openarm.bimanual.launch.py")
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                "arm_type": arm_type,
                "arm_prefix": arm_prefix,
                "use_rviz": use_rviz,
            }.items(),
        ),
        launch_pytest.actions.ReadyToTest(),
    ])


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node("test_mock_launch")
    yield node
    node.destroy_node()
    rclpy.shutdown()


def wait_for_controllers(node, namespace):
    client = node.create_client(
        ListControllers, f"{namespace}/controller_manager/list_controllers")
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        if client.wait_for_service(timeout_sec=1.0):
            future = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if future.result() and {
                    controller.name
                    for controller in future.result().controller
                    if controller.state == "active"} == CONTROLLERS:
                return
        time.sleep(1.0)
    pytest.fail("Controllers aren't active")


def wait_for_rviz(node, namespace):
    topic = f"{namespace}/robot_description"
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        if any(info.node_name == "rviz2"
               for info in node.get_subscriptions_info_by_topic(topic)):
            return
        time.sleep(1.0)
    pytest.fail(f"RViz doesn't subscribe to {topic}")


@pytest.mark.parametrize("arm_type, arm_prefix, use_rviz", [
    ("v10", "", "true"),
    ("v20", "", "true"),
    ("v20", "leader", "true"),
    ("v20", "", "false"),
])
@pytest.mark.launch(fixture=launch_description)
def test_bringup(node, arm_type, arm_prefix, use_rviz):
    namespace = f"/{arm_prefix}" if arm_prefix else ""
    wait_for_controllers(node, namespace)
    if use_rviz == "true":
        wait_for_rviz(node, namespace)
    else:
        assert "rviz2" not in node.get_node_names()
