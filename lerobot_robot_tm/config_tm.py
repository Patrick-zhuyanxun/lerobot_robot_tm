from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots import RobotConfig


@RobotConfig.register_subclass("tm")
@dataclass
class TMRobotConfig(RobotConfig):
    """Configuration for a Techman robot controlled through TM Listen Node."""

    robot_ip: str = "192.168.1.33"
    speed: float = 0.50
    accel_duration: int = 200
    ee_blend: int = 100
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
