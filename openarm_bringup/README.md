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

With the robot and planner already running, open their RViz interface separately:

```bash
ros2 launch openarm_bimanual_moveit_config moveit_rviz.launch.py robot_preset:=v2/default_bimanual
```

Use the same `arm_prefix` and `use_sim_time` as the running nodes. To edit the standard planning groups, run `ros2 launch openarm_bimanual_moveit_config setup_assistant.launch.py` and click **Load Files**. It opens V2 by default; pass `arm_type:=v10` for V1. Bringup starts the controllers listed in its controller file. To load another controller into an existing manager, use `ros2 run controller_manager spawner <controller>`. Both standard models have fixed roots and use the transforms published by `robot_state_publisher`.

## Hardware Backends

For the two stock assemblies, `v1/default_bimanual` and `v2/default_bimanual`, a bare `hardware_type` such as `mock` selects the profile in the matching bringup directory. Omitting the selector uses `mock` by default or `real` with `use_fake_hardware:=false`. For any custom preset, pass the hardware YAML directly (for example `hardware_type:=./my_robot.yaml`) or use `hardware_type:=external`. Relative paths are resolved from the launch working directory.

| Backend | Behavior |
| --- | --- |
| `mock` | Uses `mock_components/GenericSystem` with the standard V1 or V2 configuration. |
| `real` | Loads the matching V1 or V2 `real.yaml`, with explicit motor bindings and the component gain profiles. |
| `mujoco` | Runs the V2 bimanual simulation inside `mujoco_ros2_control` and uses simulation time. |
| `external` | Publishes the model and starts optional RViz. Supply joint states from an external process. The MoveIt demo also starts `move_group`. |

For MuJoCo on Jazzy, install `ros-jazzy-mujoco-ros2-control`. Run the V2 MoveIt demo with the pedestal scene from [openarm_mujoco](https://github.com/enactic/openarm_mujoco):

```bash
ros2 launch openarm_bimanual_moveit_config demo.launch.py \
  robot_preset:=v2/default_bimanual hardware_type:=mujoco \
  mujoco_model:=/path/to/openarm_mujoco/v2/pedestal/pedestal.xml \
  mujoco_headless:=true use_rviz:=false
```

Omit `mujoco_model` to use the default pedestal scene if `openarm_mujoco` and its `mujoco` Python dependency are importable in the launch environment. Set `use_rviz:=true` to plan and execute from RViz. `mujoco_headless` controls the MuJoCo viewer independently.

## Key Parameters

| Parameter | Purpose |
| --- | --- |
| `robot_preset` | Selects the assembly in the description. The MoveIt demo provides planning configurations for the two standard bimanual presets. |
| `arm_type` | Legacy shorthand for selecting the default bimanual preset when `robot_preset` is omitted. Defaults to V2. |
| `hardware_type` | Installed profile name, custom YAML path, or `external` mode. Takes precedence over `use_fake_hardware`. |
| `use_fake_hardware` | Selects the default backend when `hardware_type` is omitted. Defaults to `true`. |
| `left_can_interface`, `right_can_interface`, `can_fd` | Override the built-in `real` profile per key. Its effective defaults are `can1`, `can0`, and `true`. Explicit YAML paths use their own CAN settings. |
| `mujoco_model`, `mujoco_headless` | Scene and viewer defaults for the official MuJoCo hardware plugin when the profile omits the corresponding system parameters. |
| `controllers_file` | Controller parameters. Use an absolute path or a filename under `runtime_config_package/config/controllers`. Stock bimanual launch files have defaults. |
| `robot_controller` | Arm controller to start for a stock bimanual assembly using native ROS parameters. Defaults to `joint_trajectory_controller`. |
| `arm_prefix` | ROS namespace for the robot's nodes and topics, for example `leader`. Defaults to the root namespace. |
| `use_rviz` | Starts RViz. Defaults to `true`. |

## Hardware and Controller Configuration

Select hardware with `hardware_type` and the controller configuration with `controllers_file`. Both can be used with a custom assembly.

Selecting a hardware YAML replaces the robot preset's `systems`. Put CAN device settings in the system's `params`. Bringup passes the selected configuration to the description's `hardware_config` Xacro argument internally. For example:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py hardware_type:=/path/to/my_robot.yaml
```

The control package owns device names, bus settings, plugin selection and motor bindings. The description resolves component-local joint keys to URDF names and copies the plugin's parameter names and values into `<ros2_control>`. A different hardware plugin can use its own keys.

For the packaged **bimanual** real profile, the device and CAN FD overrides remain launch arguments:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  robot_preset:=v2/default_bimanual hardware_type:=real left_can_interface:=can3 can_fd:=false
```

For **single-arm URDF generation**, copy a profile from `config/hardware/openarm_v1.0/standalone/` or `openarm_v2.0/standalone/`. Use `arm.yaml` for a bare arm and `arm_with_gripper.yaml` for its standard gripper. Both templates use `can0`. Set `systems.openarm_hardware_interface.params.can_interface` in the copy to the device wired to this arm (for example, `can3`). V1's `default_single` includes the parallel gripper:

```bash
cp "$(ros2 pkg prefix --share openarm_bringup)/config/hardware/openarm_v1.0/standalone/arm_with_gripper.yaml" my_arm.yaml
# Edit can_interface in my_arm.yaml.
xacro "$(ros2 pkg prefix --share openarm_description)/urdf/openarm.urdf.xacro" \
  robot_preset:=v1/default_single ros2_control:=true hardware_config:="$PWD/my_arm.yaml" > openarm.urdf
```

Use the V2 templates with `v2/left_arm`, `v2/right_arm` or their `_with_pinch_gripper` presets. The template supplies the system name; the preset determines the final joint names. These files describe hardware interfaces for a single-arm caller. A launch that also starts controllers supplies its own controller configuration.

The optional top-level `runtime` chooses the process that hosts the controllers. It defaults to `ros2_control`, which starts the standard controller manager and loads the hardware plugin declared by each system, including third-party plugins. Set `runtime: mujoco` for a profile that needs the MuJoCo control node and simulation time. The [V2 MuJoCo profile](config/hardware/openarm_v2.0/mujoco.yaml) shows the separate runtime and plugin settings. An explicit `mujoco_model` or `headless` in the system's `params` takes precedence over the launch default.

A native controller YAML with `ros__parameters` is passed directly to ros2_control. Alternatively, an OpenArm controller file can declare `controllers` by component and stable joint key, with optional `idx` order and `initial_state`. Its `controller_manager.update_rate` sets the read/update/write loop frequency. Bringup resolves joint names and interfaces from the selected hardware and assembled URDF, then loads the listed controllers. Custom assemblies without a startup list can use the controller manager directly.

A trajectory controller can read a joint without commanding it. Set `command_joints` under the component using keys from its selected `joints`. Omitting the field commands every selected joint of that component. An empty list makes the component read-only for this controller. The command list follows the controller's joint order, including its optional `idx` values.

```yaml
controllers:
  trajectory:
    type: joint_trajectory_controller/JointTrajectoryController
    components:
      primary_arm: {joints: [joint1, joint2], command_joints: [joint1]}
      secondary_arm: {joints: [joint1], command_joints: []}
    command_interfaces: [position]
    state_interfaces: [position]
```

This controller reads three joint positions and commands only `primary_arm.joint1`. Use a `joint_state_broadcaster` when all joints are read-only.

The [teleoperation controller file](config/controllers/teleop.yaml) starts the position controllers and configures the trajectory controllers as inactive. Use it with the standard mock systems:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py hardware_type:=mock controllers_file:=teleop.yaml
ros2 control switch_controllers --strict \
  --deactivate left_forward_position_controller right_forward_position_controller \
  --activate left_joint_trajectory_controller right_joint_trajectory_controller
```

The [planning controller file](config/controllers/moveit.yaml) defines the trajectory controllers once for ros2_control and MoveIt. Run `ros2 launch openarm_bimanual_moveit_config demo.launch.py hardware_type:=mock controllers_file:=moveit.yaml` for the complete demo. To start only the planner for an existing bringup, use `move_group.launch.py` with the same preset, hardware, controller file and namespace.

The controller file can set `moveit_controller_manager`. The default `moveit_simple_controller_manager/MoveItSimpleControllerManager` maps controllers tagged `moveit: true` to their trajectory actions. Their resolved trajectory joint sets must be disjoint. With `moveit_ros_control_interface/Ros2ControlManager`, MoveIt discovers active controllers from ros2_control in the launch namespace. Both modes leave switching to ros2_control. These MoveIt settings apply only when starting the planner. Native ROS controller files continue to use the stock MoveIt execution mapping.


### Explicit OpenArm Motor Bindings

To bind joints in an `OpenArmHW` system, list `motor_id` values in each component's `joint_params`, in the same order as `joints`. Use unique IDs from the driver's motor table. For `ee_type: parallel_link` or `ee_type: pinch_gripper`, mark the single active gripper joint with `motor_role: [gripper]`. The driver routes that motor through the gripper controls and uses its existing CAN ID pair and motor type. This example uses the standard ID assignment under `systems.<system>.components` in a V2 configuration:

```yaml
primary_arm:
  joints: [joint1, joint2, joint3, joint4, joint5, joint6, joint7]
  joint_params:
    motor_id: [1, 2, 3, 4, 5, 6, 7]
primary_arm_end_effector:
  joints: [joint1]
  joint_params:
    motor_id: [8]
    motor_role: [gripper]
```

Use `ee_type: null` for an arm-only system. Use `joint2` for the default V1 parallel gripper. `motor_role` identifies the gripper independently of its generated name. Each `joint_params` list has one entry per listed joint. A `null` entry omits that parameter on that joint. Every OpenArmHW joint requires a motor ID.

Set gains with the component's `control_gains` profile or with per-joint `kp` and `kd`. An omitted gain uses the bound motor's driver default. Migrate system-level `kp1`–`kp7`, `kd1`–`kd7`, `kp_hand` and `kd_hand` to the corresponding joint parameters before upgrading. Direct Xacro consumers need a description revision that emits these bindings.
