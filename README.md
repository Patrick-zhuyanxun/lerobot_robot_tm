# LeRobot TM12 Plugin

LeRobot plugin for a Techman TM12 arm with an Arduino-controlled gripper.

## Default teleop command

```bash
lerobot-teleoperate \
  --robot.type=tm12 \
  --robot.robot_ip=192.168.1.33 \
  --robot.gripper_port=/dev/ttyUSB0 \
  --teleop.type=tm12_ee_keyboard \
  --teleop.include_gripper=true \
  --teleop.stream_speed_mm_per_s=50 \
  --robot.speed=0.5 \
  --robot.ee_blend=100 \
  --teleop.gripper_speed_mm_per_s=10
```

## Current defaults

- `TM12RobotConfig.robot_ip = "192.168.1.33"`
- `TM12RobotConfig.gripper_port = "/dev/ttyUSB0"`
- `TM12RobotConfig.speed = 0.5`
- `TM12RobotConfig.ee_blend = 100`
- `TM12EEKeyboardConfig.include_gripper = True`
- `TM12EEKeyboardConfig.stream_speed_mm_per_s = 50`
- `TM12EEKeyboardConfig.gripper_speed_mm_per_s = 10`

With those defaults, the shorter command is:

```bash
lerobot-teleoperate --robot.type=tm12 --teleop.type=tm12_ee_keyboard
```
