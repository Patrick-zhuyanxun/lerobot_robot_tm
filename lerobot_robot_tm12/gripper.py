"""Python bridge to the MG996R gripper Arduino firmware.

Hardware
--------
- Servo  : MG996R on Arduino pin 9
- Serial : 115200 baud, USB → /dev/ttyUSB0 or /dev/ttyACM0
- Firmware: firmware/gripper_controller/gripper_controller.ino

Arduino firmware protocol
--------------------------
Send ``G <gap_mm>\\n`` → Arduino replies ``[GAP_OK] A=xx.xx G=xx.xx``.
All constants below mirror the .ino exactly.

Geometry model
--------------
    gap(mm)   = 70 · sin((90° − angle°) · π/180) − 13.1
    angle(°)  = 90 − arcsin((gap + 13.1) / 70) · 180/π
    motor (°) = logical (°) + 2.44

Force model
-----------
    F(g) = 117.07 · (h − g) + 27.953   [gram-force]
    where  h = book thickness (mm), g = current gap (mm)

Book auto-force
---------------
    W_est  = 80 g/mm · h
    F_tgt  = clamp(W_est · 1.8, 150, 1800)
"""

import math
import threading
import time
from typing import Optional

import serial

# ---------------------------------------------------------------------------
# Physical constants  (mirror the .ino exactly)
# ---------------------------------------------------------------------------

GAP_OFFSET: float = 13.1          # mm
MOTOR_OFFSET: float = 2.44        # degrees: motor = logical + MOTOR_OFFSET

OPEN_ANGLE: float = 40.0          # logical degrees  (most open)   — matches .ino openAngle
CLOSED_ANGLE_MAX: float = 80.0    # logical degrees  (most closed) — matches .ino closedAngleMax

# Force model
K_FORCE: float = 117.07           # g·f / mm
C_FORCE: float = 27.953           # g·f

# Book weight / auto-force
WEIGHT_PER_MM: float = 80.0       # g / mm — matches .ino WEIGHT_PER_MM
GRIP_FORCE_GAIN: float = 1.8
GRIP_FORCE_MIN: float = 150.0     # g·f
GRIP_FORCE_MAX: float = 1800.0    # g·f

# Derived gap limits
GAP_MAX: float = 70.0 * math.sin(math.radians(90.0 - OPEN_ANGLE)) - GAP_OFFSET
GAP_MIN: float = 70.0 * math.sin(math.radians(90.0 - CLOSED_ANGLE_MAX)) - GAP_OFFSET


# ---------------------------------------------------------------------------
# Pure math helpers  (static, no hardware dependency)
# ---------------------------------------------------------------------------

def gap_from_angle(angle_deg: float) -> float:
    """Convert servo logical angle → gripper gap (mm)."""
    return 70.0 * math.sin(math.radians(90.0 - angle_deg)) - GAP_OFFSET


def angle_from_gap(gap_mm: float) -> float:
    """Convert gripper gap (mm) → servo logical angle (degrees)."""
    sin_val = (gap_mm + GAP_OFFSET) / 70.0
    sin_val = max(-1.0, min(1.0, sin_val))
    return 90.0 - math.degrees(math.asin(sin_val))


def clamp_gap(gap_mm: float) -> float:
    return max(GAP_MIN, min(GAP_MAX, gap_mm))


def clamp_angle(angle_deg: float) -> float:
    return max(OPEN_ANGLE, min(CLOSED_ANGLE_MAX, angle_deg))


def force_from_h_and_gap(h_mm: float, g_mm: float) -> float:
    """Estimate grip force [g·f] given book thickness h and current gap g."""
    return K_FORCE * (h_mm - g_mm) + C_FORCE


def auto_force_from_thickness(h_mm: float) -> float:
    """Compute target grip force [g·f] from book thickness (mm)."""
    weight = WEIGHT_PER_MM * h_mm
    force = weight * GRIP_FORCE_GAIN
    return max(GRIP_FORCE_MIN, min(GRIP_FORCE_MAX, force))


def compute_book_grip(thickness_mm: float) -> dict:
    """Return the full two-stage grip plan for a book of given thickness.

    Returns
    -------
    dict with keys:
        stage1_gap, stage1_angle  – approach: gap ≈ book thickness
        stage2_gap, stage2_angle  – force:    gap compressed by force model
        target_force, real_force  – g·f
        overtravel                – h − g2 (mm)
    """
    force_target = auto_force_from_thickness(thickness_mm)

    # Stage 1 – contact
    g1 = clamp_gap(thickness_mm)
    a1 = clamp_angle(angle_from_gap(g1))

    # Stage 2 – apply force
    x = (force_target - C_FORCE) / K_FORCE     # overtravel = h − g
    g2 = clamp_gap(thickness_mm - x)
    a2 = clamp_angle(angle_from_gap(g2))

    g2_real = gap_from_angle(a2)
    f_real = force_from_h_and_gap(thickness_mm, g2_real)

    return {
        "stage1_gap": g1,
        "stage1_angle": a1,
        "stage2_gap": g2,
        "stage2_angle": a2,
        "target_force": force_target,
        "real_force": f_real,
        "overtravel": thickness_mm - g2_real,
    }


# ---------------------------------------------------------------------------
# GripperController – Serial bridge to the Arduino
# ---------------------------------------------------------------------------

class GripperController:
    """Controls the MG996R gripper via Serial commands to the Arduino.

    The Arduino firmware must support:
      - ``G <gap_mm>\\n``  → moves servo to the angle that achieves *gap_mm*,
                             replies ``[GAP_OK] ...`` when done.
      - ``H <mm>\\n``      → sets book thickness for the button-based state machine.

    Parameters
    ----------
    port:
        Serial device, e.g. ``"/dev/ttyUSB0"`` or ``"/dev/ttyACM0"``.
    baudrate:
        Must match ``Serial.begin(...)`` in the Arduino sketch (default 115200).
    command_timeout:
        Seconds to wait for ``[GAP_OK]`` acknowledgement per command.
    """

    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        command_timeout: float = 3.0,
    ):
        self.port = port
        self.baudrate = baudrate
        self.command_timeout = command_timeout

        self._serial: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._current_gap: float = GAP_MAX   # track commanded state (Python side)

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    def connect(self) -> None:
        self._serial = serial.Serial(self.port, self.baudrate, timeout=self.command_timeout)
        time.sleep(2.0)          # wait for Arduino reset after DTR toggle
        self._serial.reset_input_buffer()
        # Move to open position to verify communication
        self.open()

    def disconnect(self) -> None:
        if self._serial and self._serial.is_open:
            try:
                self.open()
            except Exception:
                pass
            self._serial.close()
        self._serial = None

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    @property
    def gap(self) -> float:
        """Last commanded gap (mm). Updated on every successful ``set_gap`` call."""
        return self._current_gap

    def open(self) -> None:
        """Move gripper to fully open position (gap = GAP_MAX)."""
        self.set_gap(GAP_MAX)

    def close_to(self, gap_mm: float) -> None:
        """Alias for :pymeth:`set_gap` – move to a specific gap in mm."""
        self.set_gap(gap_mm)

    def set_gap(self, gap_mm: float) -> float:
        """Move the gripper to *gap_mm* millimetres.

        Parameters
        ----------
        gap_mm:
            Target gap in mm.  Will be clamped to [GAP_MIN, GAP_MAX].

        Returns
        -------
        float
            The actual gap sent to the servo after clamping.
        """
        if not self.is_connected:
            raise ConnectionError("Gripper is not connected.")

        gap_clamped = clamp_gap(gap_mm)
        cmd = f"G {gap_clamped:.3f}\n"

        with self._lock:
            self._serial.reset_input_buffer()
            self._serial.write(cmd.encode())
            self._serial.flush()
            self._wait_for_ack()
            self._current_gap = gap_clamped

        return gap_clamped

    def grip_book(self, thickness_mm: float, pause_between_stages: float = 0.5) -> dict:
        """Execute the two-stage grip sequence for a book of given thickness.

        Stage 1 – approach: moves gripper to gap ≈ book thickness (light contact).
        Stage 2 – force:    compresses further to apply the auto-computed grip force.

        Parameters
        ----------
        thickness_mm:
            Measured book thickness in mm.
        pause_between_stages:
            Seconds to wait between Stage 1 and Stage 2 (default 0.5 s).

        Returns
        -------
        dict
            The full grip plan (see :pyfunc:`compute_book_grip`).
        """
        plan = compute_book_grip(thickness_mm)

        self.set_gap(plan["stage1_gap"])
        time.sleep(pause_between_stages)
        self.set_gap(plan["stage2_gap"])

        return plan

    def set_book_thickness(self, thickness_mm: float) -> None:
        """Send the ``H`` command to update the Arduino's internal book thickness.

        This controls which angles the hardware button will cycle through.
        Not required for programmatic control via :pymeth:`set_gap`.
        """
        if not self.is_connected:
            raise ConnectionError("Gripper is not connected.")
        cmd = f"H {thickness_mm:.3f}\n"
        with self._lock:
            self._serial.write(cmd.encode())
            self._serial.flush()

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _wait_for_ack(self) -> None:
        """Block until ``[GAP_OK]`` is received or timeout expires."""
        deadline = time.monotonic() + self.command_timeout
        while time.monotonic() < deadline:
            line = self._serial.readline().decode(errors="replace").strip()
            if line.startswith("[GAP_OK]"):
                return
        raise TimeoutError(
            f"Gripper did not acknowledge command within {self.command_timeout} s. "
            "Check that the Arduino firmware includes the 'G <gap_mm>' command."
        )
