# OpenArm Bringup

This package provides launch files to bring up the OpenArm robot system.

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

- `openarm.bimanual.launch.py` - Dual arm configuration

## Key Parameters

- `arm_type` - Arm type: `v1.0`/`v10`/`openarm_v1.0` or `v2.0`/`v20`/`openarm_v2.0` (default: openarm_v2.0)
- `hardware_type` - `real`, `mock` or `external`. `external` starts no ros2_control; another process serves the controller interfaces and publishes `joint_states`. Overrides `use_fake_hardware` when supplied (default: empty)
- `use_fake_hardware` - Use fake hardware instead of real hardware. Ignored when `hardware_type` is supplied (default: true)
- `right_can_interface` - CAN interface to use for the right arm (default: can0)
- `left_can_interface` - CAN interface to use for the left arm (default: can1)
- `can_fd` - Use CAN-FD. Set to `false` for CAN 2.0 (default: true)
- `robot_controller` - Controller type: `joint_trajectory_controller` (default) or `forward_position_controller`
- `arm_prefix` - Namespace for the robot's nodes and topics, for example `leader` (default: empty, no namespace)
- `use_rviz` - Start RViz (default: true)

## What Gets Launched

- Robot state publisher
- Controller manager with ros2_control
- Joint state broadcasters, one per arm
- Robot controller (joint trajectory or forward position)
- Gripper controller
- RViz2 visualization (unless `use_rviz:=false`)

With `hardware_type:=external`, only the robot state publisher and RViz2
start.
