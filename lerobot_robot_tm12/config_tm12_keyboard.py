from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("tm12_keyboard")
@dataclass
class TM12KeyboardConfig(TeleoperatorConfig):
    """Keyboard teleoperator for TM12 joint-space jogging.

    Key mapping
    -----------
    Joint 1  : q / a   (+/-)
    Joint 2  : w / s   (+/-)
    Joint 3  : e / d   (+/-)
    Joint 4  : r / f   (+/-)
    Joint 5  : t / g   (+/-)
    Joint 6  : y / h   (+/-)
    Gripper  : o / p   (open / close)
    Exit     : ESC
    """

    joint_step_deg: float = 1.0   # degrees per keypress
    gripper_step_mm: float = 8.0
    include_gripper: bool = True
