"""LeRobot robot implementation for generic Techman arms via TM Listen Node."""

import asyncio
import re
import socket
import struct
import threading
import time
from typing import Any

from lerobot.cameras import make_cameras_from_configs
from lerobot.robots import Robot

from .config_tm import TMRobotConfig
from .gripper import BaseGripper

NUM_JOINTS = 6
_SVR_PORT = 5891
_SVR_RECONNECT_DELAY_S = 0.5
_SVR_SOCKET_TIMEOUT_S = 2.0
_SVR_RECV_BYTES = 4096
_SVR_BUFFER_TAIL_CHARS = 8192
_SVR_BUFFER_TAIL_BYTES = 16384
_SVR_HEADER = b"$TMSVR,"
_MIN_ARM_COMMAND_INTERVAL_S = 0.05
_MIN_JOINT_COMMAND_INTERVAL_S = 0.15
_POSE_KEYS = ("Coord_Base_Tool", "Coord_Robot_Tool", "Coord_Robot_Flange")
_POSE_KEY_PRIORITY: dict[str, int] = {k: i for i, k in enumerate(_POSE_KEYS)}
_JOINT_PATTERNS = (
    re.compile(r"Joint_Angle\s*=\s*\{([^}]*)\}"),
    re.compile(r"JointAngle\s*=\s*\{([^}]*)\}"),
)
_POSE_TEXT_PATTERNS = tuple(
    re.compile(rf"{key}\s*=\s*\{{([^}}]*)\}}")
    for key in _POSE_KEYS
)
_EE_KEYS = ("ee_x", "ee_y", "ee_z", "ee_rx", "ee_ry", "ee_rz")


class TMRobot(Robot):
    """LeRobot-compatible driver for Techman arms over TM Listen Node."""

    config_class = TMRobotConfig
    name = "tm"

    def __init__(self, config: TMRobotConfig, gripper: BaseGripper | None = None):
        super().__init__(config)
        self.config = config
        self._gripper = gripper

        self._joint_positions: list[float] = [0.0] * NUM_JOINTS
        self._tool_pose: list[float] | None = None
        self._arm_lock = threading.Lock()
        self._connected = False
        self._last_arm_command_time = 0.0
        self._last_joint_command_time = 0.0
        self._ee_streaming = False

        self._svr_thread: threading.Thread | None = None
        self._bg_loop: asyncio.AbstractEventLoop | None = None
        self._bg_thread: threading.Thread | None = None
        self._sct_writer: asyncio.StreamWriter | None = None
        self._sct_reader: asyncio.StreamReader | None = None
        self._sct_msg_cnt: int = 0

        self.cameras = make_cameras_from_configs(config.cameras)

    @property
    def observation_features(self) -> dict:
        features: dict[str, Any] = {f"joint_{i + 1}.pos": float for i in range(NUM_JOINTS)}
        features.update({key: float for key in _EE_KEYS})
        if self._gripper is not None:
            features["gripper.gap"] = float
        for cam_key, cam in self.cameras.items():
            features[cam_key] = (cam.height, cam.width, 3)
        return features

    @property
    def action_features(self) -> dict:
        features: dict[str, Any] = {f"joint_{i + 1}.pos": float for i in range(NUM_JOINTS)}
        features.update({key: float for key in _EE_KEYS})
        if self._gripper is not None:
            features["gripper.gap"] = float
        return features

    @property
    def is_connected(self) -> bool:
        gripper_ok = self._gripper is None or self._gripper.is_connected
        return self._connected and gripper_ok

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def connect(self, calibrate: bool = True) -> None:
        if self._connected:
            raise RuntimeError(f"{self} is already connected.")

        try:
            positions, tool_pose = self._read_robot_state_once(timeout=5.0)
        except Exception as exc:
            raise ConnectionError(
                f"Cannot connect to TM robot at {self.config.robot_ip}.\n"
                "Make sure a TMflow project with a Listen Node is running.\n"
                f"Original error: {exc}"
            ) from exc

        with self._arm_lock:
            self._joint_positions = list(positions)
            self._tool_pose = list(tool_pose) if tool_pose is not None else None

        self._connected = True
        self._bg_loop = asyncio.new_event_loop()
        self._bg_thread = threading.Thread(
            target=self._bg_loop.run_forever,
            daemon=True,
            name="TM-bg-loop",
        )
        self._bg_thread.start()

        try:
            self._run_coro(self._open_sct(), timeout=5.0)
        except Exception as exc:
            print(f"[TM] Warning - persistent SCT connection failed: {exc}")

        self._svr_thread = threading.Thread(
            target=self._monitor_svr_loop,
            daemon=True,
            name="TM-svr-monitor",
        )
        self._svr_thread.start()

        if self._gripper is not None:
            self._gripper.connect()

        for cam in self.cameras.values():
            cam.connect()

        print(f"[TM] Connected to {self.config.robot_ip}")

    def disconnect(self) -> None:
        if not self._connected:
            return

        self._connected = False

        if self._bg_loop is not None and self._sct_writer is not None:
            fut = asyncio.run_coroutine_threadsafe(self._close_sct(), self._bg_loop)
            try:
                fut.result(timeout=2.0)
            except Exception:
                pass

        if self._bg_loop is not None:
            self._bg_loop.call_soon_threadsafe(self._bg_loop.stop)
        if self._bg_thread is not None:
            self._bg_thread.join(timeout=3.0)
            self._bg_thread = None
        if self._bg_loop is not None:
            self._bg_loop.close()
            self._bg_loop = None

        if self._svr_thread is not None:
            self._svr_thread.join(timeout=3.0)
            self._svr_thread = None

        if self._gripper is not None:
            self._gripper.disconnect()

        for cam in self.cameras.values():
            cam.disconnect()

        print(f"[TM] Disconnected from {self.config.robot_ip}")

    def get_observation(self) -> dict[str, Any]:
        if not self._connected:
            raise ConnectionError(f"{self} is not connected.")

        with self._arm_lock:
            positions = list(self._joint_positions)
            pose = list(self._tool_pose) if self._tool_pose is not None else [0.0] * NUM_JOINTS

        obs: dict[str, Any] = {f"joint_{i + 1}.pos": positions[i] for i in range(NUM_JOINTS)}
        obs.update({key: pose[i] for i, key in enumerate(_EE_KEYS)})

        if self._gripper is not None:
            obs["gripper.gap"] = self._gripper.gap

        for cam_key, cam in self.cameras.items():
            obs[cam_key] = cam.async_read()

        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self._connected:
            raise ConnectionError(f"{self} is not connected.")

        ee_keys_requested = any(key in action for key in _EE_KEYS)
        if not ee_keys_requested and self._ee_streaming:
            self._ee_streaming = False
            self._dispatch_coro(self._send_stop_command())

        if not action:
            return action

        now = time.monotonic()
        joint_keys = tuple(f"joint_{i + 1}.pos" for i in range(NUM_JOINTS))

        if now - self._last_joint_command_time < _MIN_JOINT_COMMAND_INTERVAL_S:
            if any(key in action for key in joint_keys):
                action = {k: v for k, v in action.items() if k not in joint_keys}

        if now - self._last_arm_command_time < _MIN_ARM_COMMAND_INTERVAL_S:
            if any(key in action for key in _EE_KEYS):
                action = {k: v for k, v in action.items() if k not in _EE_KEYS}

        with self._arm_lock:
            current_positions = list(self._joint_positions)
            current_tool_pose = list(self._tool_pose) if self._tool_pose is not None else None

        target_positions = [
            float(action.get(f"joint_{i + 1}.pos", current_positions[i]))
            for i in range(NUM_JOINTS)
        ]
        if target_positions != current_positions:
            try:
                self._run_coro(self._send_joint_command(target_positions))
                self._last_joint_command_time = time.monotonic()
            except Exception as exc:
                print(f"[TM] Warning - joint command failed: {exc} target={target_positions}")

        if any(key in action for key in _EE_KEYS):
            if current_tool_pose is None:
                print("[TM] Warning - tool pose unavailable; EE command ignored.")
            else:
                target_pose = [
                    float(action.get("ee_x", current_tool_pose[0])),
                    float(action.get("ee_y", current_tool_pose[1])),
                    float(action.get("ee_z", current_tool_pose[2])),
                    float(action.get("ee_rx", current_tool_pose[3])),
                    float(action.get("ee_ry", current_tool_pose[4])),
                    float(action.get("ee_rz", current_tool_pose[5])),
                ]
                self._dispatch_coro(self._send_cartesian_abs_command(target_pose))
                self._last_arm_command_time = time.monotonic()
                self._ee_streaming = True
                with self._arm_lock:
                    self._tool_pose = target_pose

        if self._gripper is not None and "gripper.gap" in action:
            self._gripper.set_gap(float(action["gripper.gap"]))

        recorded_action: dict[str, Any] = {
            f"joint_{i + 1}.pos": target_positions[i] for i in range(NUM_JOINTS)
        }
        with self._arm_lock:
            pose = list(self._tool_pose) if self._tool_pose is not None else [0.0] * NUM_JOINTS
        recorded_action.update({key: pose[i] for i, key in enumerate(_EE_KEYS)})
        if self._gripper is not None:
            recorded_action["gripper.gap"] = self._gripper.gap
        return recorded_action

    def _run_coro(self, coro, timeout: float = 10.0):
        if self._bg_loop is None:
            raise RuntimeError("Background loop is not running.")
        future = asyncio.run_coroutine_threadsafe(coro, self._bg_loop)
        return future.result(timeout=timeout)

    def _dispatch_coro(self, coro) -> None:
        if self._bg_loop is None:
            raise RuntimeError("Background loop is not running.")
        asyncio.run_coroutine_threadsafe(coro, self._bg_loop)

    def _read_robot_state_once(self, timeout: float) -> tuple[list[float], list[float] | None]:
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
                    print(f"[TM] Warning - SVR read error, retrying: {exc}")
                    time.sleep(_SVR_RECONNECT_DELAY_S)

    def _extract_robot_state(self, payload: bytes) -> dict[str, list[float] | None]:
        state = self._extract_robot_state_from_binary_packets(payload)
        if state["joint_positions"] is not None:
            return state

        text = payload.decode("utf-8", errors="ignore")[-_SVR_BUFFER_TAIL_CHARS:]
        text_tool_pose: list[float] | None = None
        for pose_pattern in _POSE_TEXT_PATTERNS:
            match = pose_pattern.search(text)
            if match is None:
                continue
            try:
                vals = [float(v.strip()) for v in match.group(1).split(",")]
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
        packets: list[bytes] = []
        cursor = 0

        while True:
            start = buffer.find(_SVR_HEADER, cursor)
            if start < 0:
                return packets, buffer[-len(_SVR_HEADER):]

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
        best_pose_priority = len(_POSE_KEYS)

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

            if name == "Joint_Angle" and value_len == NUM_JOINTS * 4:
                joint_positions = list(struct.unpack("<6f", value))
                continue

            if name in _POSE_KEY_PRIORITY and value_len == NUM_JOINTS * 4:
                priority = _POSE_KEY_PRIORITY[name]
                if priority < best_pose_priority:
                    best_pose_priority = priority
                    tool_pose = list(struct.unpack("<6f", value))

        return {"joint_positions": joint_positions, "tool_pose": tool_pose}

    def _build_sct_packet(self, script: str) -> bytes:
        handle_id = f"TM{self._sct_msg_cnt:02d}"
        self._sct_msg_cnt = (self._sct_msg_cnt + 1) % 100
        data = f"{handle_id},{script}"
        checksum_data = f"TMSCT,{len(data)},{data},"
        checksum = 0
        for byte in checksum_data.encode("utf-8"):
            checksum ^= byte
        return f"${checksum_data}*{checksum:02X}\r\n".encode("utf-8")

    async def _open_sct(self) -> None:
        self._sct_reader, self._sct_writer = await asyncio.open_connection(self.config.robot_ip, 5890)
        asyncio.ensure_future(self._sct_drain_loop())

    async def _close_sct(self) -> None:
        if self._sct_writer is None:
            return
        try:
            self._sct_writer.close()
            await self._sct_writer.wait_closed()
        except Exception:
            pass
        self._sct_writer = None
        self._sct_reader = None

    async def _sct_drain_loop(self) -> None:
        try:
            while self._connected and self._sct_reader and not self._sct_reader.at_eof():
                try:
                    await asyncio.wait_for(self._sct_reader.read(4096), timeout=0.5)
                except asyncio.TimeoutError:
                    continue
        except Exception:
            pass

    async def _sct_write(self, packet: bytes) -> None:
        if self._sct_writer is None or self._sct_writer.is_closing():
            await self._open_sct()
        self._sct_writer.write(packet)
        await self._sct_writer.drain()

    async def _send_joint_command(self, angles: list[float]) -> None:
        speed_int = int(100 * self.config.speed)
        accel = int(self.config.accel_duration)
        angles_str = ",".join(f"{a:.6f}" for a in angles)
        await self._sct_write(self._build_sct_packet(f'PTP("JPP",{angles_str},{speed_int},{accel},0,true)'))

    async def _send_cartesian_abs_command(self, target_pose: list[float]) -> None:
        speed_int = int(100 * self.config.speed)
        accel = int(self.config.accel_duration)
        pose_str = ",".join(f"{v:.4f}" for v in target_pose)
        await self._sct_write(
            self._build_sct_packet(
                f'PTP("CPP",{pose_str},{speed_int},{accel},{self.config.ee_blend},false)'
            )
        )

    async def _send_stop_command(self) -> None:
        await self._sct_write(self._build_sct_packet("StopAndClearBuffer()"))
