"""LeRobot Robot implementation for the Techman TM12 6-DoF robot arm + MG996R gripper.

TM12 arm communication
-----------------------
The TM Listen Node exposes two TCP endpoints:
  - SVR server (port 5891): streams robot state broadcasts
  - SCT server (port 5890): accepts motion script commands

In practice, the most reliable way to read state is the same approach used by
the user's existing `TM_api.py`: open a raw socket to the SVR port and parse the
broadcast text. We keep `techmanpy` for SCT motion commands only.

Because techmanpy is async-first but LeRobot's Robot interface is synchronous,
we run a dedicated asyncio event loop in a background daemon thread for
outgoing motion commands, while a separate background thread monitors the SVR
broadcast stream.

Gripper communication
---------------------
The MG996R servo is driven by an Arduino over USB Serial.  See `gripper.py` for
the math model and `GripperController` for the Serial protocol.

Observation / action keys
--------------------------
  joint_1.pos … joint_6.pos   – TM12 joint angles (degrees)
  gripper.gap                  – gripper opening gap (mm)   [only if gripper_port set]
  <camera_name>                – (H, W, 3) uint8 image      [only if cameras configured]
"""

import asyncio
import re
import socket
import struct
import threading
import time
from typing import Any

from lerobot.cameras import make_cameras_from_configs
from lerobot.robots import Robot

from .config_tm12 import TM12RobotConfig
from .gripper import GAP_MAX, GripperController

NUM_JOINTS = 6
_SVR_PORT = 5891
_SVR_RECONNECT_DELAY_S = 0.5
_SVR_SOCKET_TIMEOUT_S = 2.0
_SVR_RECV_BYTES = 4096
_SVR_BUFFER_TAIL_CHARS = 8192
_SVR_BUFFER_TAIL_BYTES = 16384
_SVR_HEADER = b"$TMSVR,"
_MIN_ARM_COMMAND_INTERVAL_S = 0.05   # 20 Hz for EE streaming
_MIN_JOINT_COMMAND_INTERVAL_S = 0.15  # 6.7 Hz for large joint moves
_POSE_KEYS = ("Coord_Base_Tool", "Coord_Robot_Tool", "Coord_Robot_Flange")
# Lower number = higher priority; Coord_Robot_Flange is flange (no tool offset), not TCP — use last
_POSE_KEY_PRIORITY: dict[str, int] = {k: i for i, k in enumerate(_POSE_KEYS)}
_JOINT_PATTERNS = (
    re.compile(r"Joint_Angle\s*=\s*\{([^}]*)\}"),
    re.compile(r"JointAngle\s*=\s*\{([^}]*)\}"),
)
# Text-format patterns for tool pose (TM SVR broadcasts plain text on port 5891)
_POSE_TEXT_PATTERNS = tuple(
    re.compile(rf"{key}\s*=\s*\{{([^}}]*)\}}")
    for key in _POSE_KEYS
)


class TM12Robot(Robot):
    """LeRobot-compatible driver for the Techman TM12 robot arm + MG996R gripper.

    Observation space
    -----------------
    - ``joint_1.pos`` … ``joint_6.pos`` : float (degrees)
    - ``gripper.gap``                    : float (mm)  — omitted if no gripper_port
    - ``<cam_name>``                     : (H, W, 3)   — omitted if no cameras

    Action space
    ------------
    - ``joint_1.pos`` … ``joint_6.pos`` : float (degrees)
    - ``gripper.gap``                    : float (mm)  — omitted if no gripper_port

    Quick start
    -----------
    1. TMflow: run a project with an **infinite loop + Listen Node** on the TM12.
    2. Arduino: flash the updated firmware that supports the ``G <gap_mm>`` command.
    3. Connect the Arduino via USB, note the port (``ls /dev/ttyUSB*`` or ``/dev/ttyACM*``).
    4. Install deps::

           pip install techmanpy pyserial lerobot

    5. Record data::

           lerobot-record \\
             --robot.type=tm12 \\
             --robot.robot_ip=192.168.1.33 \\
             --robot.gripper_port=/dev/ttyUSB0
    """

    config_class = TM12RobotConfig
    name = "tm12"

    def __init__(self, config: TM12RobotConfig):
        super().__init__(config)
        self.config = config

        # TM12 arm state
        self._joint_positions: list[float] = [0.0] * NUM_JOINTS
        self._tool_pose: list[float] | None = None
        self._arm_lock = threading.Lock()
        self._connected = False
        self._last_arm_command_time = 0.0
        self._last_joint_command_time = 0.0
        self._ee_streaming = False  # True while EE keys are held

        self._svr_thread: threading.Thread | None = None

        # Persistent background event loop for non-blocking SCT dispatch
        self._bg_loop: asyncio.AbstractEventLoop = asyncio.new_event_loop()
        self._bg_thread: threading.Thread | None = None

        # Persistent raw TCP connection to SCT port (port 5890)
        # All motion commands go through this single connection to avoid
        # the "Connection reset by peer" that happens at 20Hz with per-command connections.
        self._sct_writer: asyncio.StreamWriter | None = None
        self._sct_reader: asyncio.StreamReader | None = None
        self._sct_msg_cnt: int = 0

        # Gripper (optional)
        # CLI passes "None" (string) when user writes --robot.gripper_port=None
        _gripper_port: str | None = config.gripper_port
        if isinstance(_gripper_port, str) and _gripper_port.strip().lower() in ("none", "null", ""):
            _gripper_port = None

        if _gripper_port:
            self._gripper: GripperController | None = GripperController(
                port=_gripper_port,
                baudrate=config.gripper_baudrate,
            )
        else:
            self._gripper = None

        # Cameras (optional)
        self.cameras = make_cameras_from_configs(config.cameras)

    # ------------------------------------------------------------------
    # Feature declarations
    # ------------------------------------------------------------------

    @property
    def observation_features(self) -> dict:
        features: dict[str, Any] = {
            f"joint_{i + 1}.pos": float for i in range(NUM_JOINTS)
        }
        features.update({"ee_x": float, "ee_y": float, "ee_z": float,
                          "ee_rx": float, "ee_ry": float, "ee_rz": float})
        if self._gripper is not None:
            features["gripper.gap"] = float
        for cam_key, cam in self.cameras.items():
            features[cam_key] = (cam.height, cam.width, 3)
        return features

    @property
    def action_features(self) -> dict:
        features: dict[str, Any] = {
            f"joint_{i + 1}.pos": float for i in range(NUM_JOINTS)
        }
        features.update({"ee_x": float, "ee_y": float, "ee_z": float,
                          "ee_rx": float, "ee_ry": float, "ee_rz": float})
        if self._gripper is not None:
            features["gripper.gap"] = float
        return features

    # ------------------------------------------------------------------
    # Connection state
    # ------------------------------------------------------------------

    @property
    def is_connected(self) -> bool:
        gripper_ok = self._gripper is None or self._gripper.is_connected
        return self._connected and gripper_ok

    # ------------------------------------------------------------------
    # Calibration  (TM12 is calibrated via TMflow; gripper has no calibration)
    # ------------------------------------------------------------------

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    # ------------------------------------------------------------------
    # Connect / disconnect
    # ------------------------------------------------------------------

    def connect(self, calibrate: bool = True) -> None:
        if self._connected:
            raise RuntimeError(f"{self} is already connected.")

        try:
            positions, tool_pose = self._read_robot_state_once(timeout=5.0)
            with self._arm_lock:
                self._joint_positions = list(positions)
                self._tool_pose = list(tool_pose) if tool_pose is not None else None
        except Exception as exc:
            raise ConnectionError(
                f"Cannot connect to TM12 at {self.config.robot_ip}.\n"
                "Make sure the TMflow project with a Listen Node is running.\n"
                f"Original error: {exc}"
            ) from exc

        self._connected = True

        self._bg_thread = threading.Thread(
            target=self._bg_loop.run_forever,
            daemon=True,
            name="TM12-bg-loop",
        )
        self._bg_thread.start()

        # Open persistent SCT connection
        try:
            fut = asyncio.run_coroutine_threadsafe(self._open_sct(), self._bg_loop)
            fut.result(timeout=5)
        except Exception as exc:
            print(f"[TM12] Warning — persistent SCT connection failed: {exc}")

        self._svr_thread = threading.Thread(
            target=self._monitor_svr_loop,
            daemon=True,
            name="TM12-svr-monitor",
        )
        self._svr_thread.start()

        # --- Gripper ---
        if self._gripper is not None:
            try:
                self._gripper.connect()
            except Exception as exc:
                # Disconnect arm before re-raising
                self._connected = False
                raise ConnectionError(
                    f"Cannot connect to gripper on {self.config.gripper_port}.\n"
                    f"Original error: {exc}"
                ) from exc

        # --- Cameras ---
        for cam in self.cameras.values():
            cam.connect()

        print(
            f"[TM12] Connected to {self.config.robot_ip}\n"
            f"[TM12] Joint positions (J1-J6 deg): "
            f"{[round(p, 2) for p in self._joint_positions]}"
        )
        if self._tool_pose is not None:
            print(
                f"[TM12] Tool pose (x,y,z,rx,ry,rz): "
                f"{[round(p, 2) for p in self._tool_pose]}"
            )
        if self._gripper is not None:
            print(f"[TM12] Gripper connected on {self.config.gripper_port} "
                  f"— gap = {self._gripper.gap:.1f} mm")

    def disconnect(self) -> None:
        if not self._connected:
            return

        self._connected = False

        # Close persistent SCT connection
        if self._sct_writer is not None:
            fut = asyncio.run_coroutine_threadsafe(self._close_sct(), self._bg_loop)
            try:
                fut.result(timeout=2)
            except Exception:
                pass

        self._bg_loop.call_soon_threadsafe(self._bg_loop.stop)
        if self._bg_thread is not None:
            self._bg_thread.join(timeout=3.0)
            self._bg_thread = None

        if self._svr_thread is not None:
            self._svr_thread.join(timeout=3.0)
            self._svr_thread = None

        if self._gripper is not None:
            self._gripper.disconnect()

        for cam in self.cameras.values():
            cam.disconnect()

        print(f"[TM12] Disconnected from {self.config.robot_ip}")

    # ------------------------------------------------------------------
    # I/O
    # ------------------------------------------------------------------

    def get_observation(self) -> dict[str, Any]:
        if not self._connected:
            raise ConnectionError(f"{self} is not connected.")

        with self._arm_lock:
            positions = list(self._joint_positions)
            _pose = list(self._tool_pose) if self._tool_pose is not None else None

        obs: dict[str, Any] = {
            f"joint_{i + 1}.pos": positions[i] for i in range(NUM_JOINTS)
        }

        if _pose is not None:
            obs.update({
                "ee_x": _pose[0], "ee_y": _pose[1], "ee_z": _pose[2],
                "ee_rx": _pose[3], "ee_ry": _pose[4], "ee_rz": _pose[5],
            })
        else:
            obs.update({"ee_x": 0.0, "ee_y": 0.0, "ee_z": 0.0,
                         "ee_rx": 0.0, "ee_ry": 0.0, "ee_rz": 0.0})

        if self._gripper is not None:
            obs["gripper.gap"] = self._gripper.gap

        for cam_key, cam in self.cameras.items():
            obs[cam_key] = cam.async_read()

        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self._connected:
            raise ConnectionError(f"{self} is not connected.")

        _EE_ABS_KEYS = ("ee_x", "ee_y", "ee_z", "ee_rx", "ee_ry", "ee_rz")

        # Detect key-release BEFORE the early return so StopAndClearBuffer() is always sent.
        # When rate-limited, the original action still has EE keys → no false stop.
        ee_keys_requested = any(k in action for k in _EE_ABS_KEYS)
        if not ee_keys_requested and self._ee_streaming:
            self._ee_streaming = False
            self._dispatch_coro(self._send_stop_command())

        if not action:
            return action

        now = time.monotonic()

        _JOINT_KEYS = (
            *(f"joint_{i + 1}.pos" for i in range(NUM_JOINTS)),
            *(f"joint_{i + 1}.delta" for i in range(NUM_JOINTS)),
        )
        _DELTA_KEYS = ("delta_x", "delta_y", "delta_z")

        # Rate-limit joint commands (slower, precise moves)
        if now - self._last_joint_command_time < _MIN_JOINT_COMMAND_INTERVAL_S:
            if any(key in action for key in _JOINT_KEYS):
                action = dict(action)
                for key in _JOINT_KEYS:
                    action.pop(key, None)

        # Rate-limit EE streaming commands (20 Hz)
        if now - self._last_arm_command_time < _MIN_ARM_COMMAND_INTERVAL_S:
            if any(key in action for key in (*_EE_ABS_KEYS, *_DELTA_KEYS)):
                action = dict(action)
                for key in (*_EE_ABS_KEYS, *_DELTA_KEYS):
                    action.pop(key, None)

        with self._arm_lock:
            current_positions = list(self._joint_positions)
            current_tool_pose = list(self._tool_pose) if self._tool_pose is not None else None

        target_positions = list(current_positions)
        should_send_arm_action = False

        for i in range(NUM_JOINTS):
            abs_key = f"joint_{i + 1}.pos"
            delta_key = f"joint_{i + 1}.delta"

            if abs_key in action:
                target_positions[i] = float(action[abs_key])
                should_send_arm_action = True

            if delta_key in action:
                target_positions[i] += float(action[delta_key])
                should_send_arm_action = True

        if should_send_arm_action and target_positions != current_positions:
            print(
                "[TM12] Joint move "
                + "  ".join(
                    f"J{i+1}:{current_positions[i]:.1f}→{target_positions[i]:.1f}"
                    for i in range(NUM_JOINTS)
                    if abs(target_positions[i] - current_positions[i]) > 0.001
                )
            )
            try:
                self._run_coro(self._send_joint_command(target_positions))
                self._last_joint_command_time = time.monotonic()
            except Exception as exc:
                print(f"[TM12] Warning — joint command failed: {exc} target={target_positions}")

        # --- Absolute Cartesian EE command (from EE streaming teleop) ---
        has_ee_abs = any(k in action for k in _EE_ABS_KEYS)
        if has_ee_abs:
            if current_tool_pose is None:
                print("[TM12] Warning — tool_pose not yet available; EE command ignored.")
            else:
                target_pose = [
                    float(action.get("ee_x",  current_tool_pose[0])),
                    float(action.get("ee_y",  current_tool_pose[1])),
                    float(action.get("ee_z",  current_tool_pose[2])),
                    float(action.get("ee_rx", current_tool_pose[3])),
                    float(action.get("ee_ry", current_tool_pose[4])),
                    float(action.get("ee_rz", current_tool_pose[5])),
                ]
                self._dispatch_coro(self._send_cartesian_abs_command(target_pose))
                self._last_arm_command_time = time.monotonic()
                with self._arm_lock:
                    self._tool_pose = target_pose

        # Mark streaming active while EE keys are held.
        if ee_keys_requested:
            self._ee_streaming = True

        # --- Delta Cartesian (legacy delta_x/y/z keys) ---
        cartesian_delta = [
            float(action.get("delta_x", 0.0)),
            float(action.get("delta_y", 0.0)),
            float(action.get("delta_z", 0.0)),
        ]
        if any(delta != 0.0 for delta in cartesian_delta):
            if current_tool_pose is None:
                print("[TM12] Warning — tool_pose not yet available; EE delta ignored.")
            else:
                try:
                    print(
                        f"[TM12] EE delta dx={cartesian_delta[0]:.2f} dy={cartesian_delta[1]:.2f} dz={cartesian_delta[2]:.2f}"
                    )
                    self._run_coro(
                        self._send_cartesian_delta_command(cartesian_delta, current_tool_pose)
                    )
                    self._last_arm_command_time = time.monotonic()
                    next_tool_pose = list(current_tool_pose)
                    next_tool_pose[0] += cartesian_delta[0]
                    next_tool_pose[1] += cartesian_delta[1]
                    next_tool_pose[2] += cartesian_delta[2]
                    with self._arm_lock:
                        self._tool_pose = next_tool_pose
                except Exception as exc:
                    print(f"[TM12] Warning — EE delta command failed: {exc} delta={cartesian_delta}")

        # Send gripper gap command
        if self._gripper is not None:
            if "gripper.gap" in action:
                self._gripper.set_gap(float(action["gripper.gap"]))
            elif "gripper.delta" in action:
                self._gripper.set_gap(self._gripper.gap + float(action["gripper.delta"]))

        # Return absolute state so the dataset always has both joint and EE representations.
        recorded_action: dict[str, Any] = {
            f"joint_{i + 1}.pos": target_positions[i] for i in range(NUM_JOINTS)
        }
        with self._arm_lock:
            _pose = list(self._tool_pose) if self._tool_pose is not None else None
        if _pose is not None:
            recorded_action.update({
                "ee_x": _pose[0], "ee_y": _pose[1], "ee_z": _pose[2],
                "ee_rx": _pose[3], "ee_ry": _pose[4], "ee_rz": _pose[5],
            })
        if self._gripper is not None:
            recorded_action["gripper.gap"] = self._gripper.gap
        return recorded_action

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _run_coro(self, coro, timeout: float = 10.0):
        """Run a coroutine on the background loop, block until done."""
        future = asyncio.run_coroutine_threadsafe(coro, self._bg_loop)
        return future.result(timeout=timeout)

    def _dispatch_coro(self, coro) -> None:
        """Fire-and-forget: submit coroutine to background loop, don't wait."""
        asyncio.run_coroutine_threadsafe(coro, self._bg_loop)

    def _read_robot_state_once(self, timeout: float) -> tuple[list[float], list[float] | None]:
        """Read one valid J1-J6 sample and best-effort tool pose from the SVR broadcast stream."""
        deadline = time.monotonic() + timeout
        last_payload = b""
        last_error: Exception | None = None

        while time.monotonic() < deadline:
            try:
                with socket.create_connection(
                    (self.config.robot_ip, _SVR_PORT),
                    timeout=min(_SVR_SOCKET_TIMEOUT_S, max(0.1, deadline - time.monotonic())),
                ) as sock:
                    sock.settimeout(min(_SVR_SOCKET_TIMEOUT_S, max(0.1, deadline - time.monotonic())))
                    buffer = b""
                    while time.monotonic() < deadline:
                        chunk = sock.recv(_SVR_RECV_BYTES)
                        if not chunk:
                            break
                        last_payload = chunk
                        buffer = (buffer + chunk)[-_SVR_BUFFER_TAIL_BYTES:]
                        state = self._extract_robot_state(buffer)
                        if state["joint_positions"] is not None:
                            return state["joint_positions"], state["tool_pose"]
            except Exception as exc:
                last_error = exc
                time.sleep(0.1)

        payload_preview = repr(last_payload[:200])
        if last_error is not None:
            raise ConnectionError(f"SVR read failed: {last_error}. Last payload: {payload_preview!r}") from last_error
        raise ConnectionError(f"Did not receive Joint_Angle from SVR. Last payload: {payload_preview!r}")

    def _monitor_svr_loop(self) -> None:
        """Background thread: keep joint positions fresh from the SVR broadcast stream."""
        while self._connected:
            try:
                with socket.create_connection(
                    (self.config.robot_ip, _SVR_PORT),
                    timeout=_SVR_SOCKET_TIMEOUT_S,
                ) as sock:
                    sock.settimeout(_SVR_SOCKET_TIMEOUT_S)
                    buffer = b""
                    while self._connected:
                        chunk = sock.recv(_SVR_RECV_BYTES)
                        if not chunk:
                            break
                        buffer = (buffer + chunk)[-_SVR_BUFFER_TAIL_BYTES:]
                        state = self._extract_robot_state(buffer)
                        if state["joint_positions"] is not None:
                            with self._arm_lock:
                                self._joint_positions = state["joint_positions"]
                                if state["tool_pose"] is not None:
                                    self._tool_pose = state["tool_pose"]
            except Exception as exc:
                if self._connected:
                    print(f"[TM12] Warning — SVR read error, retrying: {exc}")
                    time.sleep(_SVR_RECONNECT_DELAY_S)

    def _extract_robot_state(self, payload: bytes) -> dict[str, list[float] | None]:
        """Parse joint positions and tool pose from binary TMSVR packets or text payloads."""
        state = self._extract_robot_state_from_binary_packets(payload)
        if state["joint_positions"] is not None:
            return state

        text = payload.decode("utf-8", errors="ignore")[-_SVR_BUFFER_TAIL_CHARS:]
        # Try to extract tool pose from text broadcast (e.g. Coord_Base_Tool={x,y,z,rx,ry,rz})
        text_tool_pose: list[float] | None = None
        for pose_pattern in _POSE_TEXT_PATTERNS:
            pm = pose_pattern.search(text)
            if pm is None:
                continue
            try:
                vals = [float(v.strip()) for v in pm.group(1).split(",")]
            except ValueError:
                continue
            if len(vals) == NUM_JOINTS:
                text_tool_pose = vals
                break

        for pattern in _JOINT_PATTERNS:
            match = pattern.search(text)
            if match is None:
                continue

            try:
                values = [float(x.strip()) for x in match.group(1).split(",")]
            except ValueError:
                continue

            if len(values) == NUM_JOINTS:
                return {"joint_positions": values, "tool_pose": text_tool_pose}

        return {"joint_positions": None, "tool_pose": None}

    def _extract_robot_state_from_binary_packets(self, buffer: bytes) -> dict[str, list[float] | None]:
        """Parse one or more TMSVR packets from a byte stream buffer."""
        packets, _ = self._extract_tmsvr_packets(buffer)
        best_state: dict[str, list[float] | None] = {"joint_positions": None, "tool_pose": None}
        for payload in packets:
            packet_state = self._parse_state_from_payload(payload)
            if packet_state["joint_positions"] is not None:
                best_state["joint_positions"] = packet_state["joint_positions"]
            if packet_state["tool_pose"] is not None:
                best_state["tool_pose"] = packet_state["tool_pose"]
        return best_state

    def _extract_tmsvr_packets(self, buffer: bytes) -> tuple[list[bytes], bytes]:
        """Split a byte stream into complete TMSVR packet payloads."""
        packets: list[bytes] = []
        cursor = 0

        while True:
            start = buffer.find(_SVR_HEADER, cursor)
            if start < 0:
                tail = buffer[-len(_SVR_HEADER):]
                return packets, tail

            comma_1 = buffer.find(b",", start + len(_SVR_HEADER))
            if comma_1 < 0:
                return packets, buffer[start:]

            try:
                payload_len = int(buffer[start + len(_SVR_HEADER):comma_1])
            except ValueError:
                cursor = start + 1
                continue

            packet_end = comma_1 + 1 + payload_len + 4
            if len(buffer) < packet_end + 2:
                return packets, buffer[start:]

            payload = buffer[comma_1 + 1:comma_1 + 1 + payload_len]
            packets.append(payload)
            cursor = packet_end + 2

    def _parse_state_from_payload(self, payload: bytes) -> dict[str, list[float] | None]:
        """Decode the binary item list inside an SVR broadcast payload."""
        comma_1 = payload.find(b",")
        if comma_1 < 0:
            return {"joint_positions": None, "tool_pose": None}

        comma_2 = payload.find(b",", comma_1 + 1)
        if comma_2 < 0:
            return {"joint_positions": None, "tool_pose": None}

        items_blob = payload[comma_2 + 1:]
        offset = 0
        joint_positions: list[float] | None = None
        tool_pose: list[float] | None = None
        best_pose_priority: int = len(_POSE_KEYS)  # lower = better

        while offset + 4 <= len(items_blob):
            name_len = struct.unpack_from("<H", items_blob, offset)[0]
            offset += 2
            if offset + name_len + 2 > len(items_blob):
                return {"joint_positions": joint_positions, "tool_pose": tool_pose}

            name = items_blob[offset:offset + name_len].decode("utf-8", errors="ignore")
            offset += name_len

            value_len = struct.unpack_from("<H", items_blob, offset)[0]
            offset += 2
            if offset + value_len > len(items_blob):
                return {"joint_positions": joint_positions, "tool_pose": tool_pose}

            value = items_blob[offset:offset + value_len]
            offset += value_len

            if name == "Joint_Angle":
                if value_len == NUM_JOINTS * 4:
                    joint_positions = list(struct.unpack("<6f", value))
                continue

            if name in _POSE_KEY_PRIORITY and value_len == NUM_JOINTS * 4:
                priority = _POSE_KEY_PRIORITY[name]
                if priority < best_pose_priority:
                    best_pose_priority = priority
                    tool_pose = list(struct.unpack("<6f", value))

        return {"joint_positions": joint_positions, "tool_pose": tool_pose}

    def _build_sct_packet(self, script: str) -> bytes:
        """Build a raw TMSCT packet (flat format, same as techmanpy after _unfold_command)."""
        handle_id = f"TM{self._sct_msg_cnt:02d}"
        self._sct_msg_cnt = (self._sct_msg_cnt + 1) % 100
        data = f"{handle_id},{script}"
        checksum_data = f"TMSCT,{len(data)},{data},"
        checksum = 0
        for byte in checksum_data.encode("utf-8"):
            checksum ^= byte
        return f"${checksum_data}*{checksum:02X}\r\n".encode("utf-8")

    async def _open_sct(self) -> None:
        """Open a persistent raw TCP connection to TM's SCT port (5890)."""
        try:
            self._sct_reader, self._sct_writer = await asyncio.open_connection(
                self.config.robot_ip, 5890
            )
            asyncio.ensure_future(self._sct_drain_loop())
            print(f"[TM12] Persistent SCT connection established.")
        except Exception as exc:
            self._sct_writer = None
            self._sct_reader = None
            raise

    async def _close_sct(self) -> None:
        if self._sct_writer is not None:
            try:
                self._sct_writer.close()
                await self._sct_writer.wait_closed()
            except Exception:
                pass
            self._sct_writer = None
            self._sct_reader = None

    async def _sct_drain_loop(self) -> None:
        """Discard TM's OK/ERROR responses to prevent TCP receive-buffer overflow."""
        try:
            while self._connected and self._sct_reader and not self._sct_reader.at_eof():
                try:
                    await asyncio.wait_for(self._sct_reader.read(4096), timeout=0.5)
                except asyncio.TimeoutError:
                    continue
        except Exception:
            pass

    async def _sct_write(self, packet: bytes) -> None:
        """Write a packet to the persistent SCT connection, reconnecting if needed."""
        if self._sct_writer is None or self._sct_writer.is_closing():
            await self._open_sct()
        try:
            self._sct_writer.write(packet)
            await self._sct_writer.drain()
        except Exception as exc:
            print(f"[TM12] Warning — SCT write failed, reconnecting: {exc}")
            self._sct_writer = None
            self._sct_reader = None
            try:
                await self._open_sct()
                self._sct_writer.write(packet)
                await self._sct_writer.drain()
            except Exception as exc2:
                print(f"[TM12] Warning — SCT reconnect failed: {exc2}")

    async def _send_joint_command(self, angles: list[float]) -> None:
        """Send a PTP joint-space motion command via the persistent SCT connection."""
        speed_int = int(100 * self.config.speed)
        accel = int(self.config.accel_duration)
        angles_str = ",".join(f"{a:.6f}" for a in angles)
        script = f'PTP("JPP",{angles_str},{speed_int},{accel},0,true)'
        await self._sct_write(self._build_sct_packet(script))

    async def _send_cartesian_abs_command(self, target_pose: list[float]) -> None:
        """Send an absolute Cartesian PTP move via the persistent SCT connection.

        blend=100, precise=false → TM transitions immediately to the next via-point
        without stopping, giving smooth streaming motion at 20 Hz.
        """
        speed_int = int(100 * self.config.speed)
        accel = int(self.config.accel_duration)
        pose_str = ",".join(f"{v:.4f}" for v in target_pose)
        script = f'PTP("CPP",{pose_str},{speed_int},{accel},{self.config.ee_blend},false)'
        await self._sct_write(self._build_sct_packet(script))

    async def _send_stop_command(self) -> None:
        """Clear TM's motion queue so the robot stops promptly when EE keys are released."""
        script = "StopAndClearBuffer()"
        await self._sct_write(self._build_sct_packet(script))

    async def _send_cartesian_delta_command(
        self, delta_xyz: list[float], current_pose: list[float]
    ) -> None:
        """Compute absolute target from current_pose + delta and send CPP."""
        target_pose = [
            current_pose[0] + delta_xyz[0],
            current_pose[1] + delta_xyz[1],
            current_pose[2] + delta_xyz[2],
            current_pose[3],
            current_pose[4],
            current_pose[5],
        ]
        await self._send_cartesian_abs_command(target_pose)
