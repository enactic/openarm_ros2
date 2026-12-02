# OpenArm Bringup

This package provides launch files to bring up the OpenArm robot system.
Use an `openarm_description` revision that includes [hardware configuration support](https://github.com/enactic/openarm_description/pull/155).

## Quick Start

Launch the OpenArm with v2.0 configuration and fake hardware:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py
```

Launch the OpenArm with v1.0 configuration and real hardware:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py arm_type:=v10 use_fake_hardware:=false
```

## Launch Files

- `openarm_bringup/openarm.bimanual.launch.py` starts the dual-arm system.
- `openarm_bimanual_moveit_config/demo.launch.py` adds MoveIt for the standard V1 and V2 bimanual presets.

## Hardware Backends

For the two stock assemblies, `v1/default_bimanual` and `v2/default_bimanual`, a bare `hardware_type` such as `mock` selects the profile in the matching bringup directory. Omitting the selector uses `mock` by default or `real` with `use_fake_hardware:=false`. For any custom preset, pass the hardware YAML directly (for example `hardware_type:=./my_robot.yaml`) or use `hardware_type:=external`. Relative paths are resolved from the launch working directory.

| Backend | Behavior |
| --- | --- |
| `mock` | Uses `mock_components/GenericSystem` with the standard V1 or V2 configuration. |
| `real` | Uses OpenArm CAN hardware. The default path uses the systems from `openarm_description`. |
| `external` | Publishes the model and starts optional RViz. Supply joint states from an external process. The MoveIt demo also starts `move_group`. |

## Key Parameters

| Parameter | Purpose |
| --- | --- |
| `robot_preset` | Selects the assembly in the description. The MoveIt demo provides planning configurations for the two standard bimanual presets. |
| `arm_type` | Legacy shorthand for selecting the default bimanual preset when `robot_preset` is omitted. Defaults to V2. |
| `hardware_type` | Installed profile name, custom YAML path, or built-in `real` / `external` mode. Takes precedence over `use_fake_hardware`. |
| `use_fake_hardware` | Selects the default backend when `hardware_type` is omitted. Defaults to `true`. |
| `left_can_interface`, `right_can_interface`, `can_fd` | CAN settings for the default real path. Defaults are `can1`, `can0`, and `true`. |
| `controllers_file` | Controller parameters. Use an absolute path or a filename under `runtime_config_package/config/controllers`. Stock bimanual launch files have defaults. |
| `robot_controller` | Arm controller to start for a stock bimanual assembly using native ROS parameters. Defaults to `joint_trajectory_controller`. |
| `arm_prefix` | ROS namespace for the robot's nodes and topics, for example `leader`. Defaults to the root namespace. |
| `use_rviz` | Starts RViz. Defaults to `true`. |

## Hardware and Controller Configuration

For custom assemblies, bringup passes an explicitly selected native `controllers_file` to the controller manager. With no controller file it loads only the selected hardware. Automatic startup of the stock arm and gripper controllers is limited to the standard assemblies.

Selecting a hardware YAML replaces the robot preset's `systems`. Put CAN device settings in the system's `params`. Bringup passes the selected configuration to the description's `hardware_config` Xacro argument internally. For example:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py hardware_type:=/path/to/my_robot.yaml
```
