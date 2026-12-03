# Copyright 2025 Enactic, Inc.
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

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg, add_debuggable_node
from openarm_bringup.robot_launch import moveit_rviz_config, resolve_preset, standard_moveit_version
import yaml


def start_rviz(context):
    preset = resolve_preset(LaunchConfiguration('arm_type').perform(context),
                            LaunchConfiguration('robot_preset').perform(context))
    config = (Path(get_package_share_directory('openarm_bimanual_moveit_config'))
              / 'config' / standard_moveit_version(preset))
    namespace = LaunchConfiguration('arm_prefix').perform(context).strip('/')
    rviz_file = LaunchConfiguration('rviz_config').perform(context)
    if not rviz_file:
        rviz_file = moveit_rviz_config(
            config / 'moveit.rviz', namespace, context)
    display = LaunchDescription()
    add_debuggable_node(
        display, package='rviz2', executable='rviz2',
        namespace=namespace,
        arguments=['-d', rviz_file], output='log',
        parameters=[{
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'robot_description_semantic': (config / 'openarm_bimanual.srdf').read_text(),
            'robot_description_kinematics': yaml.safe_load((config / 'kinematics.yaml').read_text()),
            'robot_description_planning': yaml.safe_load((config / 'joint_limits.yaml').read_text()),
        }],
    )
    return display.entities


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm_type', default_value='v20'),
        DeclareLaunchArgument('robot_preset', default_value=''),
        DeclareLaunchArgument('arm_prefix', default_value=''),
        DeclareLaunchArgument('rviz_config', default_value=''),
        DeclareBooleanLaunchArg('use_sim_time', default_value=False),
        DeclareBooleanLaunchArg('debug', default_value=False),
        OpaqueFunction(function=start_rviz),
    ])
