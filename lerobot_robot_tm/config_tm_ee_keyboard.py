from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("tm_ee_keyboard")
@dataclass
class TMEEKeyboardConfig(TeleoperatorConfig):
    """Streaming Cartesian EE keyboard teleop for Techman robots.

    Key mapping
    -----------
    w / s : +X / -X
    a / d : +Y / -Y
    r / f : +Z / -Z
    t / g : +Rx / -Rx
    y / h : +Ry / -Ry
    u / j : +Rz / -Rz
    ESC   : exit
    """

    stream_speed_mm_per_s: float = 20.0
    stream_speed_deg_per_s: float = 10.0
    fps: int = 60
    include_rotation: bool = True
