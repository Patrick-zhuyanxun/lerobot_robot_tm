from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots import RobotConfig


@RobotConfig.register_subclass("tm12")
@dataclass
class TM12RobotConfig(RobotConfig):
    """Configuration for the Techman TM12 robot arm + MG996R gripper.

    Args:
        robot_ip: IP address of the TM12 controller (default: 192.168.1.33).
        speed: Motion speed as a fraction of maximum speed, 0.0–1.0 (default: 0.50).
        accel_duration: Acceleration duration in milliseconds (default: 200).
        gripper_port: Serial port of the Arduino that drives the MG996R gripper.
            Set to None to disable the gripper (arm-only mode).
            Typical values: "/dev/ttyUSB0" or "/dev/ttyACM0".
        gripper_baudrate: Baudrate for the Arduino Serial connection (default: 115200).
        cameras: Optional dictionary of camera configurations keyed by camera name.

    Prerequisites (on the TM12 side):
        - A TMflow project that contains an infinite loop with a **Listen Node** must be
          running on the robot controller before connecting.  The Listen Node opens the
          SCT port (5890) and SVR port (5891) that techmanpy uses.

    Prerequisites (on the gripper side):
        - The Arduino must be flashed with the updated firmware that supports the
          ``G <gap_mm>`` Serial command for programmatic gap control.
    """

    robot_ip: str = "192.168.1.33"
    speed: float = 0.50
    accel_duration: int = 200
    # Blend radius for EE streaming commands (0–100).
    # 100 = TM flows through all via-points without stopping (smooth but stops slowly).
    # 0   = TM stops at every via-point (crisp stop, more jerky motion).
    # ~50 = good balance for low-speed teleop.
    ee_blend: int = 100
    gripper_port: str | None = "/dev/ttyUSB0"
    gripper_baudrate: int = 115200
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
