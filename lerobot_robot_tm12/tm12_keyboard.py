import logging
import os
import signal
import sys
from queue import Queue
from typing import Any

from lerobot.processor import RobotAction
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_tm12_keyboard import TM12KeyboardConfig

PYNPUT_AVAILABLE = True
try:
    if ("DISPLAY" not in os.environ) and ("linux" in sys.platform):
        logging.info("No DISPLAY set. Skipping pynput import.")
        raise ImportError("pynput blocked intentionally due to no display.")

    from pynput import keyboard
except ImportError:
    keyboard = None
    PYNPUT_AVAILABLE = False
except Exception as e:
    keyboard = None
    PYNPUT_AVAILABLE = False
    logging.info(f"Could not import pynput: {e}")


class TM12Keyboard(Teleoperator):
    """Keyboard teleoperator that jogs TM12 joints and gripper.

    Key mapping
    -----------
    q / a : Joint 1  +/-          (base rotation)
    w / s : Joint 2  +/-          (shoulder)
    e / d : Joint 3  +/-          (elbow)
    r / f : Joint 4  +/-          (wrist 1)
    t / g : Joint 5  +/-          (wrist 2)
    y / h : Joint 6  +/-          (wrist 3 / tool rotation)
    o / p : gripper open / close
    esc   : exit teleop
    """

    config_class = TM12KeyboardConfig
    name = "tm12_keyboard"

    # (positive_key, negative_key) for each joint 1-6
    _JOINT_KEYMAP: list[tuple[str, str]] = [
        ("q", "a"),  # J1
        ("w", "s"),  # J2
        ("e", "d"),  # J3
        ("r", "f"),  # J4
        ("t", "g"),  # J5
        ("y", "h"),  # J6
    ]

    def __init__(self, config: TM12KeyboardConfig):
        super().__init__(config)
        self.config = config
        self.event_queue: Queue = Queue()
        self.current_pressed: dict[str, bool] = {}
        self.pending_action: dict[str, float] = {}
        self.listener = None

    @property
    def action_features(self) -> dict:
        features: dict[str, Any] = {
            f"joint_{i + 1}.delta": float for i in range(6)
        }
        if self.config.include_gripper:
            features["gripper.delta"] = float
        return features

    @property
    def feedback_features(self) -> dict:
        return {}

    @property
    def is_connected(self) -> bool:
        return PYNPUT_AVAILABLE and isinstance(self.listener, keyboard.Listener) and self.listener.is_alive()

    @property
    def is_calibrated(self) -> bool:
        return True

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        if not PYNPUT_AVAILABLE:
            raise ImportError(
                "pynput is not available. TM12 keyboard teleop requires a local keyboard listener."
            )

        logging.info(
            "TM12 keyboard teleop started.\n"
            "  q/a=J1  w/s=J2  e/d=J3  r/f=J4  t/g=J5  y/h=J6  o/p=gripper  ESC=exit"
        )
        print(
            "\n[TM12 Keyboard] Joint jog mode active.\n"
            "  q/a=J1  w/s=J2  e/d=J3  r/f=J4  t/g=J5  y/h=J6\n"
            "  o=gripper open  p=gripper close  ESC=exit\n"
        )
        self.listener = keyboard.Listener(
            on_press=self._on_press,
            on_release=self._on_release,
        )
        self.listener.start()

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def _normalize_key(self, key) -> str | None:
        if hasattr(key, "char") and key.char is not None:
            return key.char.lower()
        return None

    def _on_press(self, key) -> None:
        key_name = self._normalize_key(key)
        if key_name is not None:
            self.event_queue.put((key_name, True))

    def _on_release(self, key) -> None:
        key_name = self._normalize_key(key)
        if key_name is not None:
            self.event_queue.put((key_name, False))
        if key == keyboard.Key.esc:
            logging.info("ESC pressed, disconnecting.")
            self.disconnect()
            os.kill(os.getpid(), signal.SIGINT)

    def _drain_pressed_keys(self) -> None:
        while not self.event_queue.empty():
            key_name, is_pressed = self.event_queue.get_nowait()
            was_pressed = self.current_pressed.get(key_name, False)
            self.current_pressed[key_name] = is_pressed

            # Only trigger on the leading edge (key-down event, not held/repeat)
            if not is_pressed or was_pressed:
                continue

            # Joint delta
            for joint_idx, (pos_key, neg_key) in enumerate(self._JOINT_KEYMAP):
                delta_key = f"joint_{joint_idx + 1}.delta"
                if key_name == pos_key:
                    self.pending_action[delta_key] = (
                        self.pending_action.get(delta_key, 0.0) + self.config.joint_step_deg
                    )
                elif key_name == neg_key:
                    self.pending_action[delta_key] = (
                        self.pending_action.get(delta_key, 0.0) - self.config.joint_step_deg
                    )

            # Gripper delta
            if self.config.include_gripper:
                if key_name == "o":
                    self.pending_action["gripper.delta"] = (
                        self.pending_action.get("gripper.delta", 0.0) + self.config.gripper_step_mm
                    )
                elif key_name == "p":
                    self.pending_action["gripper.delta"] = (
                        self.pending_action.get("gripper.delta", 0.0) - self.config.gripper_step_mm
                    )

    @check_if_not_connected
    def get_action(self) -> RobotAction:
        self._drain_pressed_keys()
        action = dict(self.pending_action)
        self.pending_action.clear()
        return action

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        pass

    def disconnect(self) -> None:
        # Idempotent — safe to call even if already disconnected (e.g. ESC handler + LeRobot cleanup)
        if self.listener is not None:
            self.listener.stop()
            self.listener = None
