from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigs
from moveit_configs_utils.launches import generate_setup_assistant_launch
from openarm_bringup.robot_launch import resolve_preset, standard_moveit_version


def start_assistant(context):
    preset = resolve_preset(LaunchConfiguration('arm_type').perform(context),
                            LaunchConfiguration('robot_preset').perform(context))
    version = standard_moveit_version(preset)
    package = Path(get_package_share_directory(
        'openarm_bimanual_moveit_config'))
    if version == 'openarm_v1.0':
        package = package / 'setup_assistant' / version
    return generate_setup_assistant_launch(MoveItConfigs(package_path=package)).entities


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm_type', default_value='v20'),
        DeclareLaunchArgument('robot_preset', default_value=''),
        OpaqueFunction(function=start_assistant),
    ])
