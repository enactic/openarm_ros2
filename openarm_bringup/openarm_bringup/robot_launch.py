# Copyright 2026 Enactic, Inc.
# SPDX-License-Identifier: Apache-2.0
"""Shared model and controller setup for bringup and MoveIt."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

from .control_config import ROS2_CONTROL_MANAGER, compile_controllers, moveit_parameters

V1_ARM_TYPES = {"v1.0", "v10", "v1_0",
                "openarm_v1.0", "openarm_v10", "openarm_v1_0"}
V2_ARM_TYPES = {"v2.0", "v20", "v2_0",
                "openarm_v2.0", "openarm_v20", "openarm_v2_0"}

STANDARD_BIMANUAL = {
    'v1/default_bimanual': 'openarm_v1.0',
    'v2/default_bimanual': 'openarm_v2.0',
}


class _RosParameterDumper(yaml.SafeDumper):
    """Expand shared values because the ROS parameter parser rejects YAML aliases."""

    def ignore_aliases(self, data):
        return True


def resolve_preset(arm_type, robot_preset):
    if robot_preset:
        return robot_preset
    if arm_type in V1_ARM_TYPES:
        return 'v1/default_bimanual'
    if arm_type in V2_ARM_TYPES:
        return 'v2/default_bimanual'
    raise ValueError(f'Unknown arm_type: {arm_type}')


def standard_moveit_version(preset):
    if preset not in STANDARD_BIMANUAL:
        raise ValueError(
            f'MoveIt supports standard bimanual presets; got {preset!r}')
    return STANDARD_BIMANUAL[preset]


def moveit_rviz_config(path, namespace, context):
    """Direct the MotionPlanning display to the running move_group namespace."""
    if not namespace:
        return str(path)
    config = yaml.safe_load(Path(path).read_text())
    for display in config['Visualization Manager']['Displays']:
        if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning':
            display['Move Group Namespace'] = '/' + namespace.strip('/')
    directory = tempfile.TemporaryDirectory(prefix='openarm-moveit-rviz-')
    namespaced = Path(directory.name) / 'moveit.rviz'
    namespaced.write_text(yaml.safe_dump(config, sort_keys=False))
    context.register_event_handler(OnShutdown(
        on_shutdown=lambda event, context: directory.cleanup()))
    return str(namespaced)


def resolve_hardware(hardware_type, use_fake_hardware):
    if hardware_type:
        return hardware_type
    value = use_fake_hardware.lower()
    if value not in {"true", "false", "1", "0"}:
        raise ValueError("use_fake_hardware must be true or false")
    return "mock" if value in {"true", "1"} else "real"


def load_hardware_profile(selector, preset, directory):
    if selector == 'external':
        return '', {}
    path = Path(selector).expanduser()
    if '/' not in selector and path.suffix not in {'.yaml', '.yml'}:
        if preset not in STANDARD_BIMANUAL:
            raise ValueError(
                f'Custom preset {preset!r} requires hardware_type:=<path-to-yaml> '
                'or hardware_type:=external')
        path = directory / STANDARD_BIMANUAL[preset] / f'{selector}.yaml'
    path = path.resolve()
    if not path.is_file():
        raise ValueError(f"Hardware profile {selector!r} not found: {path}")
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or not isinstance(config.get("systems"), dict):
        raise ValueError(
            f"Hardware profile {path} must contain a systems mapping")
    return str(path), config


def resolve_mujoco_model(path):
    """Return the given MJCF scene, or openarm_mujoco's V2 pedestal scene."""
    if path:
        model = Path(path).expanduser().resolve()
    else:
        try:
            # openarm_mujoco.v2 also imports the mujoco Python package.
            from openarm_mujoco.v2 import openarm_pedestal_xml
        except ImportError as error:
            raise ValueError(
                "hardware_type:=mujoco needs mujoco_model:=<MJCF path>, or openarm_mujoco "
                f"importable from the launch Python environment ({error})"
            ) from error
        model = Path(openarm_pedestal_xml())
    if not model.is_file():
        raise ValueError(f"MuJoCo model not found: {model}")
    return str(model)


def write_hardware_config(config, cleanup):
    directory = tempfile.TemporaryDirectory(prefix="openarm-hardware-")
    cleanup.append(directory)
    path = Path(directory.name) / "hardware.yaml"
    path.write_text(yaml.safe_dump(config, sort_keys=False))
    return str(path)


def resolve_controllers_file(filename, preset, with_moveit, package):
    if not filename:
        if preset not in STANDARD_BIMANUAL:
            return None
        filename = ('openarm_bimanual_moveit_controllers.yaml' if with_moveit
                    else 'openarm_bimanual_controllers.yaml')
    path = Path(filename).expanduser()
    if not path.is_absolute():
        path = Path(get_package_share_directory(package)) / \
            'config/controllers' / path
    if not path.is_file():
        raise ValueError(f'Controller file not found: {path}')
    return path


def load_controller_profile(path):
    # Native ROS files put parameters under ros__parameters and go straight to the manager.
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or 'controllers' not in data:
        return None

    def native_node(value):
        return isinstance(value, dict) and (
            'ros__parameters' in value or any(native_node(child) for child in value.values()))

    return None if native_node(data['controllers']) else data


def start_robot(context, with_moveit=False, move_group_only=False):
    def arg(name): return LaunchConfiguration(name).perform(context)
    if context.launch_configurations.get("hardware_config"):
        raise ValueError(
            "Select the hardware YAML with hardware_type:=<path>.")
    selector = resolve_hardware(arg("hardware_type"), arg("use_fake_hardware"))
    preset = resolve_preset(arg('arm_type'), arg('robot_preset'))
    if with_moveit:
        version = standard_moveit_version(preset)
        trajectory_file = f'config/{version}/moveit_controllers.yaml'
    package = Path(get_package_share_directory("openarm_bringup"))
    description_package = Path(
        get_package_share_directory(arg("description_package")))
    entry = description_package / "urdf/openarm.urdf.xacro"
    hardware_config, config = load_hardware_profile(
        selector, preset, package / 'config/hardware')
    cleanup = []
    runtime = config.get('runtime', 'ros2_control')
    if runtime not in ('ros2_control', 'mujoco'):
        raise ValueError(f'Unknown runtime {runtime!r} in {hardware_config}')
    if selector == "real":
        fd = arg("can_fd").lower()
        if fd not in {"", "true", "false", "1", "0"}:
            raise ValueError("can_fd must be true or false")
        for side in ("left", "right"):
            params = config["systems"][f"openarm_{side}_hardware_interface"]["params"]
            interface = arg(f"{side}_can_interface")
            if interface:
                params["can_interface"] = interface
            if fd:
                params["can_fd"] = fd in {"true", "1"}
        hardware_config = write_hardware_config(config, cleanup)
    elif runtime == "mujoco":
        for system in config["systems"].values():
            if system.get("plugin") == "mujoco_ros2_control/MujocoSystemInterface":
                params = system.setdefault("params", {})
                if "mujoco_model" not in params:
                    params["mujoco_model"] = resolve_mujoco_model(
                        arg("mujoco_model"))
                params.setdefault("headless", arg(
                    "mujoco_headless").lower() in {"true", "1"})
        hardware_config = write_hardware_config(config, cleanup)

    sim_time = runtime == "mujoco"
    mappings = {
        "robot_preset": preset,
        "ros2_control": "false" if selector == "external" else "true",
        "use_fake_hardware": "false",
        "hardware_config": hardware_config,
    }

    moveit = None
    if with_moveit:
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
            .trajectory_execution(file_path=trajectory_file)
            .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
            .to_moveit_configs()
        )
        description = moveit.robot_description["robot_description"]
    else:
        description = xacro.process_file(str(entry), mappings=mappings).toxml()
    # Use this exact expansion in every consumer, including MoveIt and RViz.
    model = {"robot_description": description}
    clock = {"use_sim_time": sim_time}
    namespace = arg("arm_prefix").strip("/")
    manager_name = (
        f"/{namespace}/controller_manager" if namespace else "/controller_manager"
    )
    controller_file = resolve_controllers_file(
        arg('controllers_file'), preset, with_moveit, arg(
            'runtime_config_package')
    ) if selector != 'external' or with_moveit else None
    profile = load_controller_profile(
        controller_file) if controller_file else None
    startup = {}
    if profile is not None and selector == 'external':
        if profile.get('moveit_controller_manager') != ROS2_CONTROL_MANAGER:
            raise ValueError(
                'Select the matching hardware profile to resolve Simple controller joints')
        moveit.trajectory_execution = moveit_parameters(profile, {}, namespace)
    elif profile is not None:
        preset_file = description_package / 'presets' / f'{preset}.yaml'
        preset_config = yaml.safe_load(preset_file.read_text())
        systems = config.get('systems', preset_config.get('systems', {}))
        ros_params, startup = compile_controllers(
            profile, systems, preset_config, description)
        if with_moveit:
            moveit.trajectory_execution = moveit_parameters(
                profile, ros_params, namespace)
        if not move_group_only:
            directory = tempfile.TemporaryDirectory(prefix='openarm-control-')
            cleanup.append(directory)
            controller_file = Path(directory.name) / 'controllers.yaml'
            controller_file.write_text(
                yaml.dump(ros_params, Dumper=_RosParameterDumper))
    elif controller_file and preset in STANDARD_BIMANUAL:
        controller = arg('robot_controller')
        startup = {'active': [
            'joint_state_broadcaster', f'left_{controller}', f'right_{controller}',
            'left_gripper_controller', 'right_gripper_controller',
        ]}
    actions = []
    if cleanup:
        def remove_temporary_files(event, context):
            for directory in cleanup:
                directory.cleanup()

        actions.append(RegisterEventHandler(
            OnShutdown(on_shutdown=remove_temporary_files)))
    if not move_group_only:
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=namespace, parameters=[model, clock], output='screen',
        ))
    if not move_group_only and selector != "external":
        # The MuJoCo plugin steps the simulation inside its own control node.
        controller_files = [str(controller_file)] if controller_file else []
        actions.append(
            Node(
                package="mujoco_ros2_control" if runtime == "mujoco" else "controller_manager",
                executable="ros2_control_node",
                namespace=namespace,
                parameters=[model, *controller_files, clock],
                output="screen",
            )
        )
        for state, controllers in startup.items():
            if not controllers:
                continue
            flags = ["--inactive"] if state == "inactive" else []
            actions.append(Node(
                package="controller_manager",
                executable="spawner",
                namespace=namespace,
                arguments=[
                    *controllers,
                    *flags,
                    "-c",
                    manager_name,
                    "--controller-manager-timeout",
                    "60",
                ],
            ))
    if moveit:
        moveit_package = Path(
            get_package_share_directory("openarm_bimanual_moveit_config")
        )
        if move_group_only:
            from launch.actions import GroupAction
            from launch_ros.actions import PushROSNamespace, SetParameter
            from moveit_configs_utils.launches import generate_move_group_launch

            planner_actions = [PushROSNamespace(
                namespace)] if namespace else []
            planner_actions.append(SetParameter(
                name='use_sim_time', value=sim_time))
            planner_actions.extend(generate_move_group_launch(moveit).entities)
            actions.append(GroupAction(actions=planner_actions))
            return actions
        params = moveit.to_dict()
        limits = moveit_package / \
            f"config/{version}/pilz_cartesian_limits.yaml"
        if limits.exists():
            params.setdefault("robot_description_planning", {}).update(
                yaml.safe_load(limits.read_text())
            )
        actions.append(
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                namespace=namespace,
                parameters=[params, clock],
                output="screen",
            )
        )
        rviz_config = moveit_rviz_config(
            moveit_package / f"config/{version}/moveit.rviz", namespace, context)
    else:
        params = model
        rviz_config = description_package / "rviz/bimanual.rviz"
    actions.append(
        Node(
            package="rviz2",
            executable="rviz2",
            namespace=namespace,
            arguments=["-d", str(rviz_config)],
            remappings=[] if with_moveit else [
                ('/robot_description', 'robot_description')],
            parameters=[params, clock],
            output="log",
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )
    return actions


def generate_launch_description(with_moveit=False, move_group_only=False):
    arguments = [
        DeclareLaunchArgument(
            "description_package", default_value="openarm_description"
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="v20.urdf.xacro",
            description="Retained legacy argument; robot_preset selects the model",
        ),
        DeclareLaunchArgument(
            'arm_type', default_value='openarm_v2.0',
            description='Legacy bimanual preset shorthand when robot_preset is omitted',
        ),
        DeclareLaunchArgument(
            "robot_preset",
            default_value="",
            description="Full preset name; defaults to arm_type's standard bimanual model",
        ),
        DeclareLaunchArgument(
            "hardware_type",
            default_value="",
            description="Installed hardware profile name or YAML path; external uses a separate control process",
        ),
        DeclareLaunchArgument("use_fake_hardware", default_value="true"),
        DeclareLaunchArgument(
            "mujoco_model",
            default_value="",
            description="MJCF scene for hardware_type:=mujoco; defaults to openarm_mujoco's V2 pedestal (openarm_pedestal_xml())",
        ),
        DeclareLaunchArgument("mujoco_headless", default_value="false"),
        DeclareLaunchArgument(
            "robot_controller",
            default_value="joint_trajectory_controller",
            choices=["forward_position_controller",
                     "joint_trajectory_controller"],
        ),
        DeclareLaunchArgument(
            "runtime_config_package", default_value="openarm_bringup"
        ),
        DeclareLaunchArgument(
            'controllers_file', default_value='',
            description='Controller YAML path, relative to runtime_config_package/config/controllers or absolute',
        ),
        DeclareLaunchArgument("arm_prefix", default_value=""),
        DeclareLaunchArgument("left_can_interface", default_value=""),
        DeclareLaunchArgument("right_can_interface", default_value=""),
        DeclareLaunchArgument("can_fd", default_value=""),
        DeclareLaunchArgument("use_rviz", default_value="true"),
    ]
    return LaunchDescription(
        arguments
        + [OpaqueFunction(function=start_robot,
                          kwargs={'with_moveit': with_moveit, 'move_group_only': move_group_only})]
    )
