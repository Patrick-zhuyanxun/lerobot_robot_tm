from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("tm12_ee_keyboard")
@dataclass
class TM12EEKeyboardConfig(TeleoperatorConfig):
    """Streaming Cartesian EE keyboard teleop for TM12.

    Hold a key to move the end-effector continuously in the desired direction.
    Outputs absolute EE coordinates (ee_x/y/z/rx/ry/rz) to the robot.

    Key mapping
    -----------
    w / s : +X / -X  (forward / backward in robot base frame)
    a / d : +Y / -Y  (left / right)
    r / f : +Z / -Z  (up / down)
    t / g : +Rx / -Rx  (roll,   only if include_rotation=True)
    y / h : +Ry / -Ry  (pitch)
    u / j : +Rz / -Rz  (yaw)
    o / p : gripper open / close
    ESC   : exit
    """

    # Translation speed while key is held (mm per second of teleop loop)
    stream_speed_mm_per_s: float = 50.0
    # Rotation speed while key is held (degrees per second of teleop loop)
    stream_speed_deg_per_s: float = 30.0
    # Gripper speed (mm per second of teleop loop)
    gripper_speed_mm_per_s: float = 10.0
    # Must match --fps passed to lerobot-teleoperate (default 60)
    fps: int = 60
    # Whether gripper keys are active
    include_gripper: bool = True
    # Whether rotation keys (t/g/y/h/u/j) are active
    include_rotation: bool = False
