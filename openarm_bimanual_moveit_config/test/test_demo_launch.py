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

"""Plan and execute motions with the MoveIt demo on mock hardware."""

import os
import time

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_pytest
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
import pytest
import rclpy
from rclpy.action import ActionClient

CONTROLLERS = {
    "left_joint_state_broadcaster",
    "right_joint_state_broadcaster",
    "left_joint_trajectory_controller",
    "right_joint_trajectory_controller",
    "left_gripper_controller",
    "right_gripper_controller",
}


@launch_pytest.fixture
def launch_description(arm_type):
    launch_file = os.path.join(
        get_package_share_directory("openarm_bimanual_moveit_config"),
        "launch", "demo.launch.py")
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={"arm_type": arm_type}.items(),
        ),
        launch_pytest.actions.ReadyToTest(),
    ])


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node("test_demo_launch")
    yield node
    node.destroy_node()
    rclpy.shutdown()


def wait_for_controllers(node):
    """Wait until MoveIt can read the joint states and run controllers."""
    client = node.create_client(
        ListControllers, "/controller_manager/list_controllers")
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


@pytest.mark.parametrize("arm_type", ["v10", "v20"])
@pytest.mark.parametrize("group, joint, position", [
    ("left_arm", "openarm_left_joint4", 0.6),
    ("left_gripper", "openarm_left_finger_joint1", 0.02),
])
@pytest.mark.launch(fixture=launch_description)
def test_move(node, arm_type, group, joint, position):
    client = ActionClient(node, MoveGroup, "/move_action")
    assert client.wait_for_server(timeout_sec=120)
    wait_for_controllers(node)
    goal = MoveGroup.Goal()
    goal.request.group_name = group
    goal.request.num_planning_attempts = 3
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = 1.0
    goal.request.max_acceleration_scaling_factor = 1.0
    goal.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=joint, position=position,
                        tolerance_above=0.01, tolerance_below=0.01,
                        weight=1.0),
    ])]
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future, timeout_sec=30)
    handle = future.result()
    assert handle and handle.accepted
    future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, future, timeout_sec=60)
    assert future.result() is not None
    assert future.result().result.error_code.val == MoveItErrorCodes.SUCCESS


@pytest.mark.parametrize("arm_type", ["v10", "v20"])
@pytest.mark.launch(fixture=launch_description)
def test_robot_is_not_in_collision(node, arm_type):
    client = node.create_client(GetStateValidity, "/check_state_validity")
    assert client.wait_for_service(timeout_sec=120)
    # An empty group_name checks the whole robot, including the links that
    # no planning group moves. The diff state is the current state.
    future = client.call_async(GetStateValidity.Request(
        robot_state=RobotState(is_diff=True)))
    rclpy.spin_until_future_complete(node, future, timeout_sec=30)
    assert future.result() is not None
    assert future.result().valid, future.result().contacts
