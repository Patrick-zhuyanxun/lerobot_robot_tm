import logging
import os
import signal
import sys
import threading
from typing import Any

from lerobot.processor import RobotAction
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.decorators import check_if_already_connected

from .config_tm12_ee_keyboard import TM12EEKeyboardConfig
from .gripper import GAP_MAX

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


class TM12EEKeyboard(Teleoperator):
    """Streaming Cartesian EE keyboard teleop for TM12.

    Hold a key → the EE target moves continuously at ``stream_speed_mm_per_s``.
    Release the key → motion stops.  The target is output as absolute EE
    coordinates (``ee_x/y/z/rx/ry/rz``) which ``TM12Robot.send_action`` maps
    to a ``PTP("CPP",{...})`` motion command.

    The target is initialised from the robot's actual tool pose on the first
    ``send_feedback`` call, so there is no jump on startup.
    """

    config_class = TM12EEKeyboardConfig
    name = "tm12_ee_keyboard"

    # (positive_key, negative_key) for each EE axis
    _EE_KEYMAP: list[tuple[str, str]] = [
        ("w", "s"),  # X
        ("a", "d"),  # Y
        ("r", "f"),  # Z
        ("t", "g"),  # Rx
        ("y", "h"),  # Ry
        ("u", "j"),  # Rz
    ]
    _EE_NAMES = ["ee_x", "ee_y", "ee_z", "ee_rx", "ee_ry", "ee_rz"]

    def __init__(self, config: TM12EEKeyboardConfig):
        super().__init__(config)
        self.config = config
        self._target_pose: list[float] | None = None  # init from send_feedback
        self._gripper_target: float = 30.0
        self._keys_held: dict[str, bool] = {}
        self._lock = threading.Lock()
        self.listener = None

    # ------------------------------------------------------------------
    # Features
    # ------------------------------------------------------------------

    @property
    def action_features(self) -> dict:
        features: dict[str, Any] = {name: float for name in self._EE_NAMES}
        if self.config.include_gripper:
            features["gripper.gap"] = float
        return features

    @property
    def feedback_features(self) -> dict:
        features: dict[str, Any] = {name: float for name in self._EE_NAMES}
        if self.config.include_gripper:
            features["gripper.gap"] = float
        return features

    @property
    def is_connected(self) -> bool:
        return PYNPUT_AVAILABLE and isinstance(self.listener, keyboard.Listener) and self.listener.is_alive()

    @property
    def is_calibrated(self) -> bool:
        return True

    # ------------------------------------------------------------------
    # Connect / disconnect
    # ------------------------------------------------------------------

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        if not PYNPUT_AVAILABLE:
            raise ImportError("pynput is not available — TM12 EE keyboard needs a display.")

        print(
            "\n[TM12 EE Keyboard] Cartesian streaming mode.\n"
            "  w/s=+X/-X   a/d=+Y/-Y   r/f=+Z/-Z\n"
            + ("  t/g=+Rx/-Rx  y/h=+Ry/-Ry  u/j=+Rz/-Rz\n" if self.config.include_rotation else "")
            + "  o=gripper open  p=gripper close  ESC=exit\n"
            "  (waiting for first robot feedback to init target…)\n"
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

    # ------------------------------------------------------------------
    # Keyboard callbacks
    # ------------------------------------------------------------------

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
            logging.info("[TM12 EE Keyboard] ESC pressed, disconnecting.")
            self.disconnect()
            os.kill(os.getpid(), signal.SIGINT)

    # ------------------------------------------------------------------
    # Feedback — initialise target from robot's actual pose
    # ------------------------------------------------------------------

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        if self._target_pose is None:
            pose = [float(feedback.get(k, 0.0)) for k in self._EE_NAMES]
            if any(abs(v) > 1e-6 for v in pose[:3]):  # non-zero xyz → valid
                with self._lock:
                    self._target_pose = pose
        if self.config.include_gripper:
            gap = float(feedback.get("gripper.gap", 0.0))
            if gap > 1e-6:
                self._gripper_target = gap

    # ------------------------------------------------------------------
    # Action
    # ------------------------------------------------------------------

    def get_action(self) -> RobotAction:
        if self._target_pose is None:
            # Robot feedback not yet received — return empty (no motion)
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

        # Gripper streaming
        if self.config.include_gripper:
            if self._keys_held.get("o", False):
                self._gripper_target = min(
                    self._gripper_target + self.config.gripper_speed_mm_per_s / self.config.fps,
                    GAP_MAX,
                )
                moved = True
            elif self._keys_held.get("p", False):
                self._gripper_target = max(
                    self._gripper_target - self.config.gripper_speed_mm_per_s / self.config.fps,
                    0.0,
                )
                moved = True

        if not moved:
            # Reset so the next key-press re-syncs from the robot's actual stopped position,
            # preventing a jump caused by StopAndClearBuffer() stopping mid-way.
            with self._lock:
                self._target_pose = None
            return {}

        with self._lock:
            self._target_pose = new_target

        action: dict[str, Any] = {self._EE_NAMES[i]: new_target[i] for i in range(6)}
        if self.config.include_gripper:
            action["gripper.gap"] = self._gripper_target
        return action
