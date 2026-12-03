# Copyright 2026 Enactic, Inc.
# SPDX-License-Identifier: Apache-2.0
"""Translate shared hardware/controller configuration into ROS parameters."""

import xml.etree.ElementTree as ET

FORWARD_TYPES = {
    "forward_command_controller/ForwardCommandController": None,
    "position_controllers/JointGroupPositionController": "position",
    "velocity_controllers/JointGroupVelocityController": "velocity",
    "effort_controllers/JointGroupEffortController": "effort",
}
TRAJECTORY_TYPE = "joint_trajectory_controller/JointTrajectoryController"


ROS2_CONTROL_MANAGER = 'moveit_ros_control_interface/Ros2ControlManager'


def ordered_joints(components, owner):
    """Return (idx, component, joint) in the configured interface order."""
    indexed = any("idx" in selection for selection in components.values())
    bindings = []
    for component, selection in components.items():
        joints = selection.get("joints")
        if not isinstance(joints, list) or not all(isinstance(joint, str) for joint in joints):
            raise ValueError(
                f"{owner}: {component} must declare a joints list")
        indices = selection.get("idx") if indexed else [None] * len(joints)
        if (not isinstance(indices, list) or len(indices) != len(joints)
                or (indexed and any(type(idx) is not int or idx < 0 for idx in indices))):
            raise ValueError(
                f"{owner}: {component} requires one non-negative idx per listed joint")
        bindings.extend(zip(indices, [component] * len(joints), joints))
    if indexed:
        if len({idx for idx, _, _ in bindings}) != len(bindings):
            raise ValueError(f"{owner}: duplicate idx values")
        bindings.sort(key=lambda binding: binding[0])
    return bindings


def resolve_hardware_joints(systems, preset, robot):
    """Pair the system's local keys with Xacro's ordered, fully named joints."""
    enabled = {key for key in preset["robot"]
               ["components"] if preset[key]["enabled"]}
    urdf_systems = {system.get(
        "name"): system for system in robot.findall("ros2_control")}
    resolved = {}
    interfaces = {}
    for name, system in systems.items():
        components = {key: selection for key,
                      selection in system["components"].items() if key in enabled}
        bindings = ordered_joints(components, f"System {name}")
        if not bindings:
            continue
        emitted = urdf_systems[name].findall("joint")
        if len(bindings) != len(emitted):
            raise ValueError(
                f"System {name}: joint count differs from the generated URDF")
        for (idx, component, key), element in zip(bindings, emitted):
            if idx is not None and element.findtext('param[@name="idx"]') != str(idx):
                raise ValueError(
                    f"System {name}: idx does not match the generated URDF")
            joint = element.get("name")
            resolved[component, key] = joint
            interfaces[joint] = {
                kind: {interface.get("name") for interface in element.findall(
                    f"{kind}_interface")}
                for kind in ("command", "state")
            }
    return resolved, interfaces


def controller_joints(name, config, resolved):
    """Return trajectory/state joints and their commanded subset in controller order."""
    if "components" not in config:
        joints = config.get('joints', [])
        if config['type'] == TRAJECTORY_TYPE:
            return joints, config.get('command_joints') or joints
        return joints, joints
    if "joints" in config:
        raise ValueError(f"Controller {name}: choose components or joints")
    if config['type'] == TRAJECTORY_TYPE and 'command_joints' in config:
        raise ValueError(
            f'Controller {name}: put command_joints under each selected component')
    selection = config["components"]
    if not isinstance(selection, dict) or not all(isinstance(value, dict) for value in selection.values()):
        raise ValueError(f"Controller {name}: components must be a mapping")
    components = {}
    for component, binding in selection.items():
        joints = [key for part, key in resolved if part == component]
        if not joints:
            raise ValueError(
                f"Controller {name}: {component} has no hardware joints")
        components[component] = {"joints": joints, **binding}
    bindings = ordered_joints(components, f'Controller {name}')
    command_keys = {}
    for component, binding in components.items():
        if 'command_joints' in binding:
            if config['type'] != TRAJECTORY_TYPE:
                raise ValueError(
                    f'Controller {name}: command_joints requires a trajectory controller')
            keys = binding['command_joints']
            if (not isinstance(keys, list)
                    or not all(isinstance(key, str) and key in binding['joints'] for key in keys)
                    or len(keys) != len(set(keys))):
                raise ValueError(
                    f'Controller {name}: {component}.command_joints must list '
                    'unique selected joint keys')
            command_keys[component] = set(keys)

    result = []
    commanded = []
    for _, component, key in bindings:
        if (component, key) not in resolved:
            raise ValueError(
                f"Controller {name}: {component}.{key} is not in the hardware systems")
        joint = resolved[component, key]
        result.append(joint)
        if component not in command_keys or key in command_keys[component]:
            commanded.append(joint)
    if command_keys and not commanded:
        raise ValueError(
            f'Controller {name}: all selected joints are read-only; use a joint_state_broadcaster')
    return result, commanded


def compile_controllers(config, systems, preset, description):
    """Build native controller parameters and startup lists."""
    robot = ET.fromstring(description)
    resolved, interfaces = resolve_hardware_joints(systems, preset, robot)
    declared = config["controllers"]
    if not isinstance(declared, dict):
        raise ValueError("controllers must be a mapping")
    manager = dict(config.get("controller_manager", {}))
    ros_params = {"/**/controller_manager": {"ros__parameters": manager}}
    startup = {"active": [], "inactive": []}
    for name, definition in declared.items():
        if (not isinstance(name, str) or not isinstance(definition, dict)
                or not isinstance(definition.get("type"), str) or not definition["type"]):
            raise ValueError(
                f"Controller {name}: a name and type are required")
        state = definition.get("initial_state", "active")
        if state not in startup:
            raise ValueError(
                f"Controller {name}: initial_state must be active or inactive")
        kind = definition["type"]
        manager[name] = {"type": kind}
        startup[state].append(name)
        parameters = {key: value for key, value in definition.items()
                      if key not in {"type", "components", "initial_state", "moveit"}}
        joints, commanded = controller_joints(name, definition, resolved)
        if (not isinstance(joints, list) or not all(isinstance(joint, str) for joint in joints)
                or len(joints) != len(set(joints))):
            raise ValueError(
                f"Controller {name}: joints must be a list of unique names")
        if joints:
            parameters["joints"] = joints
        if 'components' in definition and commanded != joints:
            parameters['command_joints'] = commanded
        if (kind in FORWARD_TYPES or kind == TRAJECTORY_TYPE) and not joints:
            raise ValueError(f"Controller {name}: no hardware joints selected")
        command_interfaces = list(parameters.get("command_interfaces", []))
        if "interface_name" in parameters:
            command_interfaces.append(parameters["interface_name"])
        implicit_interface = FORWARD_TYPES.get(kind)
        if implicit_interface:
            command_interfaces.append(implicit_interface)
        required_interfaces = {
            "command": command_interfaces,
            "state": parameters.get("state_interfaces", []),
        }
        for joint in joints:
            if joint not in interfaces:
                raise ValueError(
                    f"Controller {name}: {joint} is not in the hardware systems")
            for direction, required in required_interfaces.items():
                if direction == 'command' and joint not in commanded:
                    continue
                for interface in required:
                    if interface not in interfaces[joint][direction]:
                        raise ValueError(
                            f"Controller {name}: missing {direction} interface {joint}/{interface}")
        if parameters:
            ros_params[f"/**/{name}"] = {"ros__parameters": parameters}
    return ros_params, startup


def moveit_parameters(profile, ros_params, namespace):
    """Build execution settings for move_group from the selected controller profile."""
    simple = 'moveit_simple_controller_manager/MoveItSimpleControllerManager'
    plugin = profile.get('moveit_controller_manager', simple)
    params = {'moveit_controller_manager': plugin,
              'moveit_manage_controllers': False}
    if plugin == ROS2_CONTROL_MANAGER:
        params['ros_control_namespace'] = '/' + namespace
        return params
    if plugin != simple:
        raise ValueError(f'Unsupported MoveIt controller manager: {plugin}')

    mapping = {'controller_names': []}
    owners = {}
    for name, definition in profile['controllers'].items():
        if not definition.get('moveit', False):
            continue
        if definition['type'] != TRAJECTORY_TYPE:
            raise ValueError(
                f'Controller {name}: moveit requires a JointTrajectoryController')
        joints = ros_params[f'/**/{name}']['ros__parameters']['joints']
        for joint in joints:
            if joint in owners:
                raise ValueError(
                    f'MoveIt controllers {owners[joint]} and {name} both cover joint {joint}')
            owners[joint] = name
        mapping['controller_names'].append(name)
        mapping[name] = {
            'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
            'joints': joints, 'default': True,
        }
    if not owners:
        raise ValueError(
            'Simple MoveIt execution requires a controller with moveit: true')
    params['moveit_simple_controller_manager'] = mapping
    return params
