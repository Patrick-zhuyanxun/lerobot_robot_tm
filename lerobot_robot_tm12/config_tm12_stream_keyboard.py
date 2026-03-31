from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("tm12_stream_keyboard")
@dataclass
class TM12StreamKeyboardConfig(TeleoperatorConfig):
    """Streaming keyboard teleop for TM12.

    Hold a key to move continuously; release to stop.
    Outputs absolute joint positions (joint_N.pos) directly.

    Key mapping
    -----------
    q / a : Joint 1  +/-
    w / s : Joint 2  +/-
    e / d : Joint 3  +/-
    r / f : Joint 4  +/-
    t / g : Joint 5  +/-
    y / h : Joint 6  +/-
    o / p : gripper open / close
    ESC   : exit
    """

    # Speed while key is held (degrees per second of teleop loop)
    stream_speed_deg_per_s: float = 20.0
    # Gripper speed while key is held (mm per second of teleop loop)
    gripper_speed_mm_per_s: float = 8.0
    # Teleop loop fps (must match --fps passed to lerobot-teleoperate, default 60)
    fps: int = 60
    include_gripper: bool = True
