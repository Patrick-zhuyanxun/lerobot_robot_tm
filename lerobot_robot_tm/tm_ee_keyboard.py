import logging
import os
import signal
import sys
import threading
from typing import Any

from lerobot.processor import RobotAction
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.decorators import check_if_already_connected

from .config_tm_ee_keyboard import TMEEKeyboardConfig

PYNPUT_AVAILABLE = True
try:
    if ("DISPLAY" not in os.environ) and ("linux" in sys.platform):
        raise ImportError("pynput blocked: no DISPLAY")
    from pynput import keyboard
except ImportError:
    keyboard = None
    PYNPUT_AVAILABLE = False
except Exception as e:
    keyboard = None
    PYNPUT_AVAILABLE = False
    logging.info(f"Could not import pynput: {e}")


class TMEEKeyboard(Teleoperator):
    """Streaming Cartesian EE keyboard teleop for Techman robots."""

    config_class = TMEEKeyboardConfig
    name = "tm_ee_keyboard"

    _EE_KEYMAP: list[tuple[str, str]] = [
        ("w", "s"),
        ("a", "d"),
        ("r", "f"),
        ("t", "g"),
        ("y", "h"),
        ("u", "j"),
    ]
    _EE_NAMES = ["ee_x", "ee_y", "ee_z", "ee_rx", "ee_ry", "ee_rz"]

    def __init__(self, config: TMEEKeyboardConfig):
        super().__init__(config)
        self.config = config
        self._target_pose: list[float] | None = None
        self._keys_held: dict[str, bool] = {}
        self._lock = threading.Lock()
        self.listener = None

    @property
    def action_features(self) -> dict:
        return {name: float for name in self._EE_NAMES}

    @property
    def feedback_features(self) -> dict:
        return {name: float for name in self._EE_NAMES}

    @property
    def is_connected(self) -> bool:
        return PYNPUT_AVAILABLE and isinstance(self.listener, keyboard.Listener) and self.listener.is_alive()

    @property
    def is_calibrated(self) -> bool:
        return True

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        if not PYNPUT_AVAILABLE:
            raise ImportError("pynput is not available — TM EE keyboard needs a display.")

        print(
            "\n[TM EE Keyboard] Cartesian streaming mode.\n"
            "  w/s=+X/-X   a/d=+Y/-Y   r/f=+Z/-Z\n"
            + ("  t/g=+Rx/-Rx  y/h=+Ry/-Ry  u/j=+Rz/-Rz\n" if self.config.include_rotation else "")
            + "  ESC=exit\n"
            "  (waiting for first robot feedback to init target...)\n"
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

    def disconnect(self) -> None:
        if self.listener is not None:
            self.listener.stop()
            self.listener = None

    def _normalize_key(self, key) -> str | None:
        if hasattr(key, "char") and key.char is not None:
            return key.char.lower()
        return None

    def _on_press(self, key) -> None:
        k = self._normalize_key(key)
        if k is not None:
            self._keys_held[k] = True

    def _on_release(self, key) -> None:
        k = self._normalize_key(key)
        if k is not None:
            self._keys_held[k] = False
        if key == keyboard.Key.esc:
            logging.info("[TM EE Keyboard] ESC pressed, disconnecting.")
            self.disconnect()
            os.kill(os.getpid(), signal.SIGINT)

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        if self._target_pose is not None:
            return

        pose = [float(feedback.get(k, 0.0)) for k in self._EE_NAMES]
        if any(abs(v) > 1e-6 for v in pose[:3]):
            with self._lock:
                self._target_pose = pose

    def get_action(self) -> RobotAction:
        if self._target_pose is None:
            return {}

        step_xyz = self.config.stream_speed_mm_per_s / self.config.fps
        step_rpy = self.config.stream_speed_deg_per_s / self.config.fps
        steps = [step_xyz, step_xyz, step_xyz, step_rpy, step_rpy, step_rpy]

        with self._lock:
            new_target = list(self._target_pose)

        moved = False
        for i, (pos_key, neg_key) in enumerate(self._EE_KEYMAP):
            if i >= 3 and not self.config.include_rotation:
                continue
            if self._keys_held.get(pos_key, False):
                new_target[i] += steps[i]
                moved = True
            elif self._keys_held.get(neg_key, False):
                new_target[i] -= steps[i]
                moved = True

        if not moved:
            with self._lock:
                self._target_pose = None
            return {}

        with self._lock:
            self._target_pose = new_target

        return {self._EE_NAMES[i]: new_target[i] for i in range(6)}
