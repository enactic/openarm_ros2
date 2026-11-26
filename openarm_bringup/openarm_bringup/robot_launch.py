# Copyright 2025-2026 Enactic, Inc.
# Copyright 2024 Stogl Robotics Consulting UG (haftungsbeschränkt)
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

"""Shared model and controller setup for bringup and MoveIt."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

V1_ARM_TYPES = {"v1.0", "v10", "v1_0",
                "openarm_v1.0", "openarm_v10", "openarm_v1_0"}
V2_ARM_TYPES = {"v2.0", "v20", "v2_0",
                "openarm_v2.0", "openarm_v20", "openarm_v2_0"}


def resolve_version(arm_type):
    if arm_type in V1_ARM_TYPES:
        return "openarm_v1.0"
    if arm_type in V2_ARM_TYPES:
        return "openarm_v2.0"
    raise ValueError(
        f"Invalid arm_type: '{arm_type}'. Please specify openarm_v1.0 or openarm_v2.0.")


def resolve_hardware(hardware_type, use_fake_hardware):
    if hardware_type:
        return hardware_type
    return "mock" if use_fake_hardware.lower() in {"true", "1"} else "real"


def start_robot(context, use_moveit=False):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    version = resolve_version(arg("arm_type"))
    backend = resolve_hardware(arg("hardware_type"), arg("use_fake_hardware"))
    description_package = Path(
        get_package_share_directory(arg("description_package")))
    entry = (description_package / "assets/robot" / version / "urdf"
             / f"{version.replace('.', '')}.urdf.xacro")
    mappings = {
        "arm_type": arg("arm_type"),
        "bimanual": "true",
        "use_fake_hardware": "true" if backend == "mock" else "false",
        "ros2_control": "false" if backend == "external" else "true",
        "left_can_interface": arg("left_can_interface"),
        "right_can_interface": arg("right_can_interface"),
        "can_fd": arg("can_fd"),
    }

    moveit = None
    if use_moveit:
        from moveit_configs_utils import MoveItConfigsBuilder

        moveit = (
            MoveItConfigsBuilder(
                "openarm", package_name="openarm_bimanual_moveit_config"
            )
            .robot_description(file_path=entry, mappings=mappings)
            .robot_description_semantic(
                file_path=f"config/{version}/openarm_bimanual.srdf"
            )
            .robot_description_kinematics(file_path=f"config/{version}/kinematics.yaml")
            .joint_limits(file_path=f"config/{version}/joint_limits.yaml")
            .trajectory_execution(file_path=f"config/{version}/moveit_controllers.yaml")
            .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
            .to_moveit_configs()
        )
        description = moveit.robot_description["robot_description"]
    else:
        description = xacro.process_file(str(entry), mappings=mappings).toxml()
    # Use this exact expansion in every consumer, including MoveIt and RViz.
    model = {"robot_description": description}
    # MoveIt's RViz plugin uses absolute action names, so the MoveIt demo
    # keeps ignoring arm_prefix.
    namespace = "" if use_moveit else arg("arm_prefix").strip("/")
    manager_name = (
        f"/{namespace}/controller_manager" if namespace else "/controller_manager"
    )
    controllers_file = (
        Path(get_package_share_directory(arg("runtime_config_package")))
        / "config/controllers"
        / arg("controllers_file")
    )
    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=namespace,
            parameters=[model],
            output="screen",
        ),
    ]
    if backend != "external":
        controller = arg("robot_controller")
        actions += [
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                namespace=namespace,
                parameters=[model, str(controllers_file)],
                output="both",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                namespace=namespace,
                arguments=[
                    "joint_state_broadcaster",
                    f"left_{controller}",
                    f"right_{controller}",
                    "left_gripper_controller",
                    "right_gripper_controller",
                    "-c",
                    manager_name,
                ],
            ),
        ]
    if moveit:
        moveit_package = Path(
            get_package_share_directory("openarm_bimanual_moveit_config")
        )
        params = moveit.to_dict()
        limits = moveit_package / \
            f"config/{version}/pilz_cartesian_limits.yaml"
        params.setdefault("robot_description_planning", {}).update(
            yaml.safe_load(limits.read_text()))
        actions.append(
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                namespace=namespace,
                parameters=[params],
                output="screen",
            )
        )
        rviz_config = moveit_package / f"config/{version}/moveit.rviz"
        rviz_parameters = [params]
    else:
        rviz_config = description_package / "rviz/bimanual.rviz"
        rviz_parameters = []
    actions.append(
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            namespace=namespace,
            arguments=["-d", str(rviz_config)],
            # The RViz configurations read the absolute /robot_description.
            remappings=[("/robot_description", "robot_description")],
            parameters=rviz_parameters,
            output="log",
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )
    return actions


def generate_launch_description(use_moveit=False):
    arguments = [
        DeclareLaunchArgument(
            "description_package",
            default_value="openarm_description",
            description="Description package with robot URDF/xacro files.",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="v20.urdf.xacro",
            description="Unused; arm_type selects the model.",
        ),
        DeclareLaunchArgument(
            "arm_type",
            default_value="openarm_v2.0",
            description="Arm type. Accepts: v1.0, v10, openarm_v1.0, v2.0, v20, openarm_v2.0, etc.",
        ),
        DeclareLaunchArgument(
            "hardware_type",
            default_value="",
            choices=["", "external", "mock", "real"],
            description="real, mock or external. external starts no ros2_control; another process serves the controller interfaces (command topics or trajectory actions) and publishes joint_states. Overrides use_fake_hardware when supplied.",
        ),
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="true",
            description="Use fake hardware instead of real hardware. Ignored when hardware_type is supplied.",
        ),
        DeclareLaunchArgument(
            "robot_controller",
            default_value="joint_trajectory_controller",
            choices=["forward_position_controller",
                     "joint_trajectory_controller"],
            description="Robot controller to start.",
        ),
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value="openarm_bringup",
            description="Package with the controller's configuration in config folder.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="openarm_bimanual_moveit_controllers.yaml"
            if use_moveit
            else "openarm_bimanual_controllers.yaml",
            description="Controllers file to use.",
        ),
        DeclareLaunchArgument(
            "arm_prefix",
            default_value="",
            description="Prefix for the arm for topic namespacing.",
        ),
        DeclareLaunchArgument(
            "left_can_interface",
            default_value="can1",
            description="CAN interface to use for the left arm.",
        ),
        DeclareLaunchArgument(
            "right_can_interface",
            default_value="can0",
            description="CAN interface to use for the right arm.",
        ),
        DeclareLaunchArgument(
            "can_fd",
            default_value="true",
            description="Use CAN-FD. Set to false for CAN 2.0.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Start RViz.",
        ),
    ]
    return LaunchDescription(
        arguments
        + [OpaqueFunction(function=start_robot,
                          kwargs={"use_moveit": use_moveit})]
    )
