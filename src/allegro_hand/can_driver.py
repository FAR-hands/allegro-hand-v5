"""
CAN driver for Allegro Hand using python-can (SocketCAN).

This module handles low-level CAN communication with the Allegro Hand hardware.
"""

import logging
import math
import struct
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import can
import numpy as np

from allegro_hand.exceptions import AllegroCANError, AllegroConnectionError, AllegroTimeoutError

logger = logging.getLogger(__name__)

# CAN Message IDs (from candef.h)
# Commands
ID_CMD_SYSTEM_ON = 0x40
ID_CMD_SYSTEM_OFF = 0x41
ID_CMD_SET_TORQUE = 0x60  # Base ID, +0..3 for each finger
ID_CMD_SET_POSE = 0xE0  # Base ID, +0..3 for each finger
ID_CMD_SET_PERIOD = 0x81
ID_CMD_FINGERTIP = 0x50  # Base ID, +0..3 for each finger
ID_CMD_CONFIG = 0x68

# RTR (Request) IDs
ID_RTR_HAND_INFO = 0x80
ID_RTR_SERIAL = 0x88
ID_RTR_FINGER_POSE = 0x20  # Base ID, +0..3 for each finger
ID_RTR_IMU_DATA = 0x30
ID_RTR_TEMPERATURE = 0x38  # Base ID, +0..3 for each sensor

# Constants
NUM_FINGERS = 4
NUM_JOINTS_PER_FINGER = 4
NUM_JOINTS = NUM_FINGERS * NUM_JOINTS_PER_FINGER  # 16
POSITION_SCALE = (math.pi / 180.0) * 0.088  # Convert raw to radians
CAN_BITRATE = 1000000  # 1 Mbps


@dataclass
class HandInfo:
    """Information about the connected hand."""

    hardware_version: str = ""
    firmware_version: str = ""
    serial_number: str = ""
    hand_type: str = ""  # "right" or "left"
    hardware_type: str = ""  # "A" (non-geared) or "B" (geared)
    servo_on: bool = False


@dataclass
class HandState:
    """Current state of the hand."""

    positions: np.ndarray = field(default_factory=lambda: np.zeros(NUM_JOINTS))
    velocities: np.ndarray = field(default_factory=lambda: np.zeros(NUM_JOINTS))
    temperatures: np.ndarray = field(default_factory=lambda: np.zeros(NUM_JOINTS))
    tactile: np.ndarray = field(default_factory=lambda: np.zeros(NUM_FINGERS))
    position_ready_flags: int = 0  # Bitmask for received finger data
    timestamp: float = 0.0

    def all_positions_ready(self) -> bool:
        """Check if all finger positions have been received."""
        return self.position_ready_flags == 0x0F

    def reset_ready_flags(self) -> None:
        """Reset position ready flags for next cycle."""
        self.position_ready_flags = 0


class AllegroCANDriver:
    """
    CAN driver for Allegro Hand using python-can.

    This class handles low-level CAN communication with the hand hardware,
    including sending torque commands and receiving position feedback.
    """

    def __init__(
        self,
        channel: str = "can0",
        bitrate: int = CAN_BITRATE,
        strict: bool = False,
    ):
        """
        Initialize CAN driver.

        Args:
            channel: CAN interface name (e.g., "can0").
            bitrate: CAN bus bitrate (default: 1000000).
            strict: If True, raise exceptions on errors. If False, log warnings.
        """
        self.channel = channel
        self.bitrate = bitrate
        self.strict = strict

        self._bus: Optional[can.Bus] = None
        self._connected = False
        self._hand_info = HandInfo()
        self._state = HandState()

        # Callbacks for state updates
        self._position_callback: Optional[Callable[[np.ndarray], None]] = None
        self._tactile_callback: Optional[Callable[[np.ndarray], None]] = None

    @property
    def connected(self) -> bool:
        """Check if connected to CAN bus."""
        return self._connected

    @property
    def hand_info(self) -> HandInfo:
        """Get hand information."""
        return self._hand_info

    @property
    def state(self) -> HandState:
        """Get current hand state."""
        return self._state

    def set_strict_mode(self, strict: bool) -> None:
        """Enable or disable strict error handling."""
        self.strict = strict

    def connect(self) -> None:
        """
        Connect to CAN bus.

        Raises:
            AllegroConnectionError: If connection fails.
        """
        if self._connected:
            logger.warning("Already connected to CAN bus")
            return

        try:
            self._bus = can.Bus(
                channel=self.channel,
                interface="socketcan",
                bitrate=self.bitrate,
            )
            self._connected = True
            logger.info(f"Connected to CAN bus on {self.channel}")

            # Flush any pending messages
            self._flush_rx_buffer()

        except Exception as e:
            msg = f"Failed to connect to CAN bus on {self.channel}: {e}"
            if self.strict:
                raise AllegroConnectionError(msg) from e
            logger.error(msg)

    def disconnect(self) -> None:
        """Disconnect from CAN bus."""
        if not self._connected:
            return

        try:
            # Turn off servos before disconnecting
            self.servo_off()
            time.sleep(0.01)

            if self._bus:
                self._bus.shutdown()
                self._bus = None

            self._connected = False
            logger.info("Disconnected from CAN bus")

        except Exception as e:
            logger.warning(f"Error during disconnect: {e}")
            self._connected = False

    def _flush_rx_buffer(self) -> None:
        """Flush receive buffer."""
        if not self._bus:
            return

        for _ in range(100):
            msg = self._bus.recv(timeout=0.001)
            if msg is None:
                break

    def _send_message(self, arbitration_id: int, data: bytes = b"", is_rtr: bool = False) -> bool:
        """
        Send a CAN message.

        Args:
            arbitration_id: CAN message ID (will be shifted left by 2).
            data: Message data bytes.
            is_rtr: If True, send as RTR (Remote Transmission Request).

        Returns:
            True if sent successfully, False otherwise.
        """
        if not self._connected or not self._bus:
            if self.strict:
                raise AllegroCANError("Not connected to CAN bus")
            return False

        try:
            msg = can.Message(
                arbitration_id=arbitration_id << 2,
                data=data,
                is_remote_frame=is_rtr,
                is_extended_id=False,
            )
            self._bus.send(msg)
            return True

        except can.CanError as e:
            msg = f"Failed to send CAN message: {e}"
            if self.strict:
                raise AllegroCANError(msg) from e
            logger.warning(msg)
            return False

    def _receive_message(self, timeout: float = 0.001) -> Optional[Tuple[int, bytes]]:
        """
        Receive a CAN message.

        Args:
            timeout: Receive timeout in seconds.

        Returns:
            Tuple of (arbitration_id, data) or None if no message.
        """
        if not self._connected or not self._bus:
            return None

        try:
            msg = self._bus.recv(timeout=timeout)
            if msg is None:
                return None

            if msg.is_error_frame:
                logger.warning("Received CAN error frame")
                return None

            # Shift ID right by 2 (inverse of send)
            arb_id = msg.arbitration_id >> 2
            return (arb_id, bytes(msg.data))

        except can.CanError as e:
            logger.warning(f"CAN receive error: {e}")
            return None

    def servo_on(self) -> bool:
        """
        Turn on servo motors.

        Returns:
            True if command sent successfully.
        """
        logger.info("Turning servos ON")
        success = self._send_message(ID_CMD_SYSTEM_ON)
        if success:
            self._hand_info.servo_on = True
        return success

    def servo_off(self) -> bool:
        """
        Turn off servo motors.

        Returns:
            True if command sent successfully.
        """
        logger.info("Turning servos OFF")
        success = self._send_message(ID_CMD_SYSTEM_OFF)
        if success:
            self._hand_info.servo_on = False
        return success

    def set_period(
        self,
        position_period_ms: int = 3,
        imu_period_ms: int = 0,
        temperature_period_ms: int = 0,
    ) -> bool:
        """
        Set data reporting periods.

        Args:
            position_period_ms: Position reporting period in milliseconds.
            imu_period_ms: IMU reporting period (0 to disable).
            temperature_period_ms: Temperature reporting period (0 to disable).

        Returns:
            True if command sent successfully.
        """
        data = struct.pack("<HHH", position_period_ms, imu_period_ms, temperature_period_ms)
        return self._send_message(ID_CMD_SET_PERIOD, data)

    def request_hand_info(self) -> bool:
        """Request hand hardware/firmware information."""
        return self._send_message(ID_RTR_HAND_INFO, is_rtr=True)

    def request_serial(self) -> bool:
        """Request hand serial number."""
        return self._send_message(ID_RTR_SERIAL, is_rtr=True)

    def request_finger_pose(self, finger_index: int) -> bool:
        """
        Request position data for a specific finger.

        Args:
            finger_index: Finger index (0-3).

        Returns:
            True if request sent successfully.
        """
        if not 0 <= finger_index < NUM_FINGERS:
            raise ValueError(f"Invalid finger index: {finger_index}")
        return self._send_message(ID_RTR_FINGER_POSE + finger_index, is_rtr=True)

    def set_torques(self, torques: np.ndarray) -> bool:
        """
        Send torque commands to all fingers.

        Args:
            torques: Array of 16 torque values.

        Returns:
            True if all commands sent successfully.
        """
        if len(torques) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} torques, got {len(torques)}")

        success = True
        for finger_idx in range(NUM_FINGERS):
            base_joint = finger_idx * NUM_JOINTS_PER_FINGER
            finger_torques = torques[base_joint : base_joint + NUM_JOINTS_PER_FINGER]

            # Convert to PWM values (signed 16-bit integers)
            pwm_values = []
            for t in finger_torques:
                # Clamp to valid range
                pwm = int(np.clip(t, -32767, 32767))
                pwm_values.append(pwm)

            # Pack as 4 signed shorts (little-endian)
            data = struct.pack("<hhhh", *pwm_values)
            if not self._send_message(ID_CMD_SET_TORQUE + finger_idx, data):
                success = False

        return success

    def process_messages(self, timeout: float = 0.001, max_messages: int = 100) -> int:
        """
        Process incoming CAN messages.

        Args:
            timeout: Timeout for each receive in seconds.
            max_messages: Maximum number of messages to process.

        Returns:
            Number of messages processed.
        """
        count = 0
        for _ in range(max_messages):
            result = self._receive_message(timeout=timeout)
            if result is None:
                break

            arb_id, data = result
            self._parse_message(arb_id, data)
            count += 1

        return count

    def _parse_message(self, arb_id: int, data: bytes) -> None:
        """
        Parse a received CAN message.

        Args:
            arb_id: Arbitration ID (already shifted).
            data: Message data bytes.
        """
        # Finger position messages
        if ID_RTR_FINGER_POSE <= arb_id <= ID_RTR_FINGER_POSE + 3:
            finger_idx = arb_id - ID_RTR_FINGER_POSE
            self._parse_finger_pose(finger_idx, data)

        # Hand info
        elif arb_id == ID_RTR_HAND_INFO:
            self._parse_hand_info(data)

        # Serial number
        elif arb_id == ID_RTR_SERIAL:
            self._parse_serial(data)

        # Temperature
        elif ID_RTR_TEMPERATURE <= arb_id <= ID_RTR_TEMPERATURE + 3:
            sensor_idx = arb_id - ID_RTR_TEMPERATURE
            self._parse_temperature(sensor_idx, data)

        # Tactile/fingertip sensors
        elif arb_id in (ID_CMD_FINGERTIP, ID_CMD_FINGERTIP + 2):
            finger_idx = arb_id - ID_CMD_FINGERTIP
            self._parse_tactile(finger_idx, data)

        # IMU data
        elif arb_id == ID_RTR_IMU_DATA:
            self._parse_imu(data)

        else:
            logger.debug(f"Unknown CAN message ID: 0x{arb_id:02X}")

    def _parse_finger_pose(self, finger_idx: int, data: bytes) -> None:
        """Parse finger position message."""
        if len(data) < 8:
            logger.warning(f"Invalid finger pose data length: {len(data)}")
            return

        # Unpack 4 signed 16-bit integers
        raw_positions = struct.unpack("<hhhh", data[:8])

        # Convert to radians
        base_joint = finger_idx * NUM_JOINTS_PER_FINGER
        for i, raw in enumerate(raw_positions):
            self._state.positions[base_joint + i] = raw * POSITION_SCALE

        # Mark this finger's data as received
        self._state.position_ready_flags |= (1 << finger_idx)
        self._state.timestamp = time.time()

        # Call callback if all positions received
        if self._state.all_positions_ready() and self._position_callback:
            self._position_callback(self._state.positions.copy())

    def _parse_hand_info(self, data: bytes) -> None:
        """Parse hand information message."""
        if len(data) < 7:
            return

        hw_version = f"0x{data[1]:02X}{data[0]:02X}"
        fw_version = f"0x{data[3]:02X}{data[2]:02X}"
        servo_on = bool(data[6] & 0x01)

        self._hand_info.hardware_version = hw_version
        self._hand_info.firmware_version = fw_version
        self._hand_info.servo_on = servo_on

        logger.info(f"Hand info - HW: {hw_version}, FW: {fw_version}, Servo: {servo_on}")

    def _parse_serial(self, data: bytes) -> None:
        """Parse serial number message."""
        if len(data) < 8:
            return

        serial = data[:8].decode("ascii", errors="replace")
        self._hand_info.serial_number = serial

        # Extract hand type from serial (position 3: 'R' or 'L')
        if len(serial) > 3:
            self._hand_info.hand_type = "right" if serial[3] == "R" else "left"

        # Extract hardware type (position 2: 'A' or 'B')
        if len(serial) > 2:
            self._hand_info.hardware_type = serial[2]

        logger.info(
            f"Hand serial: {serial}, Type: {self._hand_info.hand_type}, "
            f"Hardware: {self._hand_info.hardware_type}"
        )

    def _parse_temperature(self, sensor_idx: int, data: bytes) -> None:
        """Parse temperature message."""
        if len(data) < 4:
            return

        base_joint = sensor_idx * NUM_JOINTS_PER_FINGER
        for i in range(min(4, len(data))):
            self._state.temperatures[base_joint + i] = data[i]

    def _parse_tactile(self, finger_idx: int, data: bytes) -> None:
        """Parse tactile sensor message."""
        if len(data) < 8:
            return

        # Two 32-bit signed integers per message
        tactile1, tactile2 = struct.unpack("<ii", data[:8])

        # Apply filtering and bounds checking
        for i, val in enumerate([tactile1, tactile2]):
            idx = finger_idx + i
            if idx < NUM_FINGERS:
                if 0 <= val <= 5000:
                    # Simple low-pass filter
                    alpha = 0.25
                    self._state.tactile[idx] = (
                        alpha * val + (1 - alpha) * self._state.tactile[idx]
                    )

        if self._tactile_callback:
            self._tactile_callback(self._state.tactile.copy())

    def _parse_imu(self, data: bytes) -> None:
        """Parse IMU data message."""
        if len(data) < 6:
            return

        roll, pitch, yaw = struct.unpack("<hhh", data[:6])
        logger.debug(f"IMU: roll={roll}, pitch={pitch}, yaw={yaw}")

    def set_position_callback(self, callback: Optional[Callable[[np.ndarray], None]]) -> None:
        """Set callback for position updates."""
        self._position_callback = callback

    def set_tactile_callback(self, callback: Optional[Callable[[np.ndarray], None]]) -> None:
        """Set callback for tactile updates."""
        self._tactile_callback = callback

    def read_positions(self, timeout: float = 0.1) -> np.ndarray:
        """
        Read current joint positions (blocking).

        Args:
            timeout: Maximum time to wait for all positions.

        Returns:
            Array of 16 joint positions in radians.

        Raises:
            AllegroTimeoutError: If timeout waiting for positions.
        """
        self._state.reset_ready_flags()
        start_time = time.time()

        while not self._state.all_positions_ready():
            if time.time() - start_time > timeout:
                if self.strict:
                    raise AllegroTimeoutError("Timeout waiting for position data")
                logger.warning("Timeout waiting for position data")
                break

            self.process_messages(timeout=0.001)

        return self._state.positions.copy()

    def initialize_hand(self, timeout: float = 1.0) -> bool:
        """
        Initialize hand communication.

        This requests hand info, serial, flushes buffers, and enables servos.

        Args:
            timeout: Timeout for initialization.

        Returns:
            True if initialization successful.
        """
        if not self._connected:
            if self.strict:
                raise AllegroConnectionError("Not connected to CAN bus")
            return False

        logger.info("Initializing hand...")

        # Flush buffer
        self._flush_rx_buffer()

        # Turn off servos first
        self.servo_off()
        time.sleep(0.01)

        # Request hand info
        self.request_hand_info()
        time.sleep(0.1)
        self.process_messages()

        # Request serial
        self.request_serial()
        time.sleep(0.1)
        self.process_messages()

        # Set communication period (3ms for positions)
        self.set_period(position_period_ms=3)
        time.sleep(0.01)

        # Turn on servos
        self.servo_on()
        time.sleep(0.1)

        logger.info("Hand initialization complete")
        return True
