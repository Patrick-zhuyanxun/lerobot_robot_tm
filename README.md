# LeRobot TM Plugin

Minimal LeRobot plugin for Techman robot arms using a TMflow project with a Listen Node.

This public package keeps the TM robot driver and one EE keyboard teleop. It does not ship any concrete gripper driver or firmware. If you need a gripper, implement your own extension against `BaseGripper`.

## Install

```bash
git clone https://github.com/Patrick-zhuyanxun/lerobot_robot_tm.git
cd lerobot_robot_tm
uv pip install .
```

or

```bash
git clone https://github.com/Patrick-zhuyanxun/lerobot_robot_tm.git
cd lerobot_robot_tm
pip install .
```

## Requirements

- A Techman robot reachable over TCP/IP
- A TMflow project running an infinite loop with a Listen Node
- LeRobot installed in the target Python environment

## Usage

Teleoperate with the generic TM robot type and EE keyboard teleop:

```bash
lerobot-teleoperate \
  --robot.type=tm \
  --robot.robot_ip=192.168.1.33 \
  --teleop.type=tm_ee_keyboard
```

Record data:

```bash
lerobot-record \
  --robot.type=tm \
  --robot.robot_ip=192.168.1.33 \
  --dataset.repo_id=<user>/<dataset>
```

## RealSense Camera

This plugin already supports LeRobot camera configs through `robot.cameras`. To use an Intel RealSense camera:

1. Install the RealSense SDK and `pyrealsense2`.
2. Find the camera serial number:

```bash
lerobot-find-cameras realsense
```

3. Pass the RealSense config through `--robot.cameras`.

Single camera teleop example:

```bash
lerobot-teleoperate \
  --robot.type=tm \
  --robot.robot_ip=192.168.1.33 \
  --teleop.type=tm_ee_keyboard \
  --robot.cameras="{front: {type: intelrealsense, serial_number_or_name: 'YOUR_SERIAL', width: 640, height: 480, fps: 30}}"
```

Single camera recording example:

```bash
lerobot-record \
  --robot.type=tm \
  --robot.robot_ip=192.168.1.33 \
  --dataset.repo_id=<user>/<dataset> \
  --robot.cameras="{front: {type: intelrealsense, serial_number_or_name: 'YOUR_SERIAL', width: 640, height: 480, fps: 30}}"
```

To enable depth:

```bash
--robot.cameras="{front: {type: intelrealsense, serial_number_or_name: 'YOUR_SERIAL', width: 640, height: 480, fps: 30, use_depth: true}}"
```

Notes:

- LeRobot uses `intelrealsense` as the camera `type`.
- `fps`, `width`, and `height` must either all be set or all omitted.
- You can add multiple cameras by adding more entries to the `robot.cameras` dictionary.

## Keyboard Teleop

- `w/s`: `+X / -X`
- `a/d`: `+Y / -Y`
- `r/f`: `+Z / -Z`
- `t/g`: `+Rx / -Rx`
- `y/h`: `+Ry / -Ry`
- `u/j`: `+Rz / -Rz`
- `esc`: exit

## Gripper Extension

The package exports `BaseGripper` as a minimal extension point. To add a gripper:

1. Implement a concrete class that subclasses `BaseGripper`.
2. Pass that object into your own `TMRobot(...)` construction path or subclass `TMRobot`.
3. Expose gripper-specific action or observation keys only in your derived integration.

## Public API

```python
from lerobot_robot_tm import TMRobot, TMRobotConfig, TMEEKeyboard, TMEEKeyboardConfig, BaseGripper
```
