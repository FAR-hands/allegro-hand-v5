"""
Main AllegroHand class providing high-level control interface.

This module provides the primary user-facing API for controlling the Allegro Hand.
"""

import logging
import time
from contextlib import contextmanager
from typing import Callable, List, Optional, Tuple, Union

import numpy as np

from allegro_hand.bhand import BHand, HandType, HardwareType, MotionType, NUM_JOINTS, NUM_FINGERS
from allegro_hand.can_driver import AllegroCANDriver, HandInfo, HandState
from allegro_hand.control_loop import ControlLoop, ControlLoopStats, EmergencyStop
from allegro_hand.exceptions import (
    AllegroConnectionError,
    AllegroError,
    AllegroStateError,
)

logger = logging.getLogger(__name__)

# Default home position (approximate neutral pose)
DEFAULT_HOME_POSITION = np.array([
    # Index finger
    0.0, 0.3, 0.3, 0.3,
    # Middle finger
    0.0, 0.3, 0.3, 0.3,
    # Ring finger (pinky)
    0.0, 0.3, 0.3, 0.3,
    # Thumb
    1.0, 0.3, 0.3, 0.3,
])


class AllegroHand:
    """
    High-level interface for controlling Allegro Hand V5.

    This class provides a user-friendly API for:
    - Connecting to and initializing the hand
    - Executing predefined grasps
    - Position control
    - Direct torque control (advanced)
    - Reading sensor data

    Example:
        >>> hand = AllegroHand(hand_type="right", can_channel="can0")
        >>> hand.connect()
        >>> hand.home()
        >>> positions = hand.get_positions()
        >>> hand.grasp_3()
        >>> hand.disconnect()
    """

    def __init__(
        self,
        hand_type: Union[str, HandType] = "right",
        hardware_type: Union[str, HardwareType] = "B",
        can_channel: str = "can0",
        control_frequency: float = 500.0,
        strict: bool = False,
    ):
        """
        Initialize AllegroHand interface.

        Args:
            hand_type: "left" or "right" (or HandType enum).
            hardware_type: "A" (non-geared) or "B" (geared) (or HardwareType enum).
            can_channel: CAN interface name (e.g., "can0").
            control_frequency: Control loop frequency in Hz (default: 500).
            strict: If True, raise exceptions on errors. If False, log warnings.
        """
        # Parse hand type
        if isinstance(hand_type, str):
            hand_type = HandType.RIGHT if hand_type.lower() == "right" else HandType.LEFT
        self._hand_type = hand_type

        # Parse hardware type
        if isinstance(hardware_type, str):
            hardware_type = (
                HardwareType.A_NON_GEARED if hardware_type.upper() == "A" else HardwareType.B_GEARED
            )
        self._hardware_type = hardware_type

        self._can_channel = can_channel
        self._control_frequency = control_frequency
        self._strict = strict

        # Components (created on connect)
        self._can_driver: Optional[AllegroCANDriver] = None
        self._bhand: Optional[BHand] = None
        self._control_loop: Optional[ControlLoop] = None
        self._emergency_stop: Optional[EmergencyStop] = None

        # State
        self._connected = False
        self._motion_time = 1.0  # Default motion time for movements
        self._grasp_force = 2.0  # Default grasp force

    @property
    def connected(self) -> bool:
        """Check if connected to hand."""
        return self._connected

    @property
    def hand_type(self) -> HandType:
        """Get hand type (left or right)."""
        return self._hand_type

    @property
    def hardware_type(self) -> HardwareType:
        """Get hardware type (geared or non-geared)."""
        return self._hardware_type

    @property
    def hand_info(self) -> Optional[HandInfo]:
        """Get hand information (available after connect)."""
        if self._can_driver:
            return self._can_driver.hand_info
        return None

    @property
    def stats(self) -> Optional[ControlLoopStats]:
        """Get control loop statistics."""
        if self._control_loop:
            return self._control_loop.stats
        return None

    def set_strict_mode(self, strict: bool) -> None:
        """
        Enable or disable strict error handling.

        Args:
            strict: If True, raise exceptions on errors.
        """
        self._strict = strict
        if self._can_driver:
            self._can_driver.set_strict_mode(strict)

    def connect(self) -> None:
        """
        Connect to the Allegro Hand.

        This initializes CAN communication, the BHand library,
        and starts the control loop.

        Raises:
            AllegroConnectionError: If connection fails (in strict mode).
        """
        if self._connected:
            logger.warning("Already connected")
            return

        try:
            logger.info(
                f"Connecting to Allegro Hand ({self._hand_type.name}, "
                f"{self._hardware_type.name}) on {self._can_channel}"
            )

            # Create CAN driver
            self._can_driver = AllegroCANDriver(
                channel=self._can_channel,
                strict=self._strict,
            )
            self._can_driver.connect()

            # Initialize hand communication
            if not self._can_driver.initialize_hand():
                raise AllegroConnectionError("Failed to initialize hand")

            # Create BHand instance
            self._bhand = BHand(self._hand_type)
            self._bhand.set_hardware_type(self._hardware_type)
            self._bhand.set_time_interval(1.0 / self._control_frequency)
            self._bhand.set_motion_time(self._motion_time)

            # Create control loop
            self._control_loop = ControlLoop(
                can_driver=self._can_driver,
                bhand=self._bhand,
                frequency=self._control_frequency,
            )

            # Create emergency stop handler
            self._emergency_stop = EmergencyStop(self._control_loop, self._can_driver)

            # Start control loop
            self._control_loop.start()

            self._connected = True
            logger.info("Connected to Allegro Hand")

            # Wait a moment for initial data
            time.sleep(0.1)

        except Exception as e:
            self._cleanup()
            if self._strict:
                raise AllegroConnectionError(f"Failed to connect: {e}") from e
            logger.error(f"Failed to connect: {e}")

    def disconnect(self) -> None:
        """Disconnect from the Allegro Hand."""
        if not self._connected:
            return

        logger.info("Disconnecting from Allegro Hand")

        # Go to safe position first
        try:
            self.off()
            time.sleep(0.1)
        except Exception as e:
            logger.warning(f"Error during safe shutdown: {e}")

        self._cleanup()
        logger.info("Disconnected from Allegro Hand")

    def _cleanup(self) -> None:
        """Clean up resources."""
        if self._control_loop:
            self._control_loop.stop()
            self._control_loop = None

        if self._can_driver:
            self._can_driver.disconnect()
            self._can_driver = None

        self._bhand = None
        self._emergency_stop = None
        self._connected = False

    def _check_connected(self) -> None:
        """Check if connected and raise if not."""
        if not self._connected:
            raise AllegroStateError("Not connected to hand. Call connect() first.")

    # ==================== Grasp Commands ====================

    def home(self) -> None:
        """Move to home position."""
        self._check_connected()
        logger.info("Moving to home position")
        self._control_loop.set_motion_type(MotionType.HOME)

    def grasp_3(self) -> None:
        """Execute 3-finger grasp (index, middle, thumb)."""
        self._check_connected()
        logger.info("Executing 3-finger grasp")
        self._control_loop.set_motion_type(MotionType.GRASP_3)

    def grasp_4(self) -> None:
        """Execute 4-finger grasp (all fingers)."""
        self._check_connected()
        logger.info("Executing 4-finger grasp")
        self._control_loop.set_motion_type(MotionType.GRASP_4)

    def pinch_it(self) -> None:
        """Execute index-thumb pinch grasp."""
        self._check_connected()
        logger.info("Executing index-thumb pinch")
        self._control_loop.set_motion_type(MotionType.PINCH_IT)

    def pinch_mt(self) -> None:
        """Execute middle-thumb pinch grasp."""
        self._check_connected()
        logger.info("Executing middle-thumb pinch")
        self._control_loop.set_motion_type(MotionType.PINCH_MT)

    def pinch(self) -> None:
        """Execute pinch grasp (alias for pinch_it)."""
        self.pinch_it()

    def envelop(self) -> None:
        """Execute enveloping grasp."""
        self._check_connected()
        logger.info("Executing envelop grasp")
        self._control_loop.set_motion_type(MotionType.ENVELOP)

    def gravity_comp(self) -> None:
        """Enable gravity compensation mode."""
        self._check_connected()
        logger.info("Enabling gravity compensation")
        self._control_loop.set_motion_type(MotionType.GRAVITY_COMP)

    def off(self) -> None:
        """Turn off motors (gravity compensation off)."""
        self._check_connected()
        logger.info("Turning motors off")
        self._control_loop.set_motion_type(MotionType.NONE)

    # ==================== Position Control ====================

    def move_to(
        self,
        positions: Union[List[float], np.ndarray],
        wait: bool = True,
        timeout: float = 5.0,
        threshold: float = 0.05,
        duration: Optional[float] = None,
    ) -> bool:
        """
        Move to specified joint positions.

        Args:
            positions: Target joint positions (16 values in radians).
            wait: If True, block until position reached or timeout.
            timeout: Maximum time to wait (seconds).
            threshold: Position error threshold for "reached" (radians).
            duration: If specified, interpolate trajectory over this many seconds
                      for smooth motion. If None, move as fast as PD controller allows.

        Returns:
            True if position reached (when wait=True), False otherwise.
        """
        self._check_connected()

        positions = np.asarray(positions, dtype=np.float64)
        if len(positions) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} positions, got {len(positions)}")

        logger.debug(f"Moving to position: {positions}")

        if duration is not None and duration > 0:
            # Interpolated trajectory for smooth motion
            return self._move_to_interpolated(positions, duration, wait, timeout, threshold)

        # Direct PD control (fast, potentially jerky)
        self._control_loop.set_desired_positions(positions)
        self._control_loop.set_motion_type(MotionType.JOINT_PD)

        if not wait:
            return True

        # Wait for position to be reached
        start_time = time.time()
        while time.time() - start_time < timeout:
            current = self.get_positions()
            error = np.abs(current - positions).max()
            if error < threshold:
                logger.debug(f"Position reached (error: {error:.4f})")
                return True
            time.sleep(0.01)

        logger.warning(f"Timeout waiting for position (error: {error:.4f})")
        return False

    def _move_to_interpolated(
        self,
        target: np.ndarray,
        duration: float,
        wait: bool,
        timeout: float,
        threshold: float,
    ) -> bool:
        """
        Move to target position with smooth trajectory interpolation.

        Uses minimum-jerk trajectory for smooth acceleration and deceleration.
        """
        start_pos = self.get_positions()
        start_time = time.time()

        # Switch to joint PD mode
        self._control_loop.set_motion_type(MotionType.JOINT_PD)

        # Interpolation loop
        while True:
            elapsed = time.time() - start_time

            if elapsed >= duration:
                # Set final target
                self._control_loop.set_desired_positions(target)
                break

            # Minimum-jerk trajectory (smooth S-curve)
            # s goes from 0 to 1 over duration
            s = elapsed / duration
            # Minimum jerk: s_smooth = 10*s^3 - 15*s^4 + 6*s^5
            s_smooth = 10 * s**3 - 15 * s**4 + 6 * s**5

            # Interpolate position
            interpolated = start_pos + s_smooth * (target - start_pos)
            self._control_loop.set_desired_positions(interpolated)

            time.sleep(0.002)  # 500Hz update rate

        if not wait:
            return True

        # Wait for final position to be reached
        wait_start = time.time()
        remaining_timeout = max(0.1, timeout - duration)
        while time.time() - wait_start < remaining_timeout:
            current = self.get_positions()
            error = np.abs(current - target).max()
            if error < threshold:
                logger.debug(f"Position reached (error: {error:.4f})")
                return True
            time.sleep(0.01)

        error = np.abs(self.get_positions() - target).max()
        logger.warning(f"Timeout waiting for position (error: {error:.4f})")
        return False

    def get_positions(self) -> np.ndarray:
        """
        Get current joint positions.

        Returns:
            Array of 16 joint positions in radians.
        """
        self._check_connected()
        return self._control_loop.current_positions

    def get_velocities(self) -> np.ndarray:
        """
        Get current joint velocities.

        Returns:
            Array of 16 joint velocities in radians/second.
        """
        self._check_connected()
        return self._control_loop.current_velocities

    def get_torques(self) -> np.ndarray:
        """
        Get current commanded torques.

        Returns:
            Array of 16 torque values.
        """
        self._check_connected()
        return self._control_loop.current_torques

    # ==================== Tactile Sensing ====================

    def get_tactile(self) -> np.ndarray:
        """
        Get tactile sensor readings.

        Returns:
            Array of 4 tactile values (one per finger).
        """
        self._check_connected()
        return self._can_driver.state.tactile.copy()

    # ==================== Parameter Configuration ====================

    def set_motion_time(self, time_seconds: float) -> None:
        """
        Set motion time for movements.

        Args:
            time_seconds: Motion time in seconds.
        """
        self._check_connected()
        self._motion_time = time_seconds
        self._bhand.set_motion_time(time_seconds)
        logger.debug(f"Motion time set to {time_seconds}s")

    def set_grasp_force(self, force: float) -> None:
        """
        Set grasping force.

        Args:
            force: Grasp force value.
        """
        self._check_connected()
        self._grasp_force = force
        forces = np.full(NUM_FINGERS, force)
        self._bhand.set_grasping_force(forces)
        logger.debug(f"Grasp force set to {force}")

    def set_orientation(self, roll: float, pitch: float, yaw: float) -> None:
        """
        Set palm orientation for gravity compensation.

        Args:
            roll: Roll angle in radians.
            pitch: Pitch angle in radians.
            yaw: Yaw angle in radians.
        """
        self._check_connected()
        self._bhand.set_orientation(roll, pitch, yaw)

    def set_pd_gains(self, kp: np.ndarray, kd: np.ndarray) -> None:
        """
        Set PD control gains.

        Args:
            kp: Proportional gains (16 values).
            kd: Derivative gains (16 values).
        """
        self._check_connected()
        self._bhand.set_gains(np.asarray(kp), np.asarray(kd))

    # ==================== Advanced Control ====================

    @contextmanager
    def torque_mode(self):
        """
        Context manager for direct torque control.

        Example:
            >>> with hand.torque_mode():
            ...     hand.set_torques([...])
        """
        self._check_connected()

        # Save current state
        # Note: Direct torque control bypasses BHand, so we just
        # provide access to set_torques while in this context

        try:
            yield self
        finally:
            # Return to safe mode
            self.gravity_comp()

    def set_torques(self, torques: Union[List[float], np.ndarray]) -> None:
        """
        Set joint torques directly.

        Warning: This bypasses the BHand control algorithm.
        Use within torque_mode() context for safety.

        Args:
            torques: Array of 16 torque values.
        """
        self._check_connected()

        torques = np.asarray(torques, dtype=np.float64)
        if len(torques) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} torques, got {len(torques)}")

        # Convert to PWM and send directly
        pwm_torques = torques * 1.43 * 1000
        pwm_torques = np.clip(pwm_torques, -240, 240)
        self._can_driver.set_torques(pwm_torques)

    # ==================== Callbacks ====================

    def set_position_callback(
        self, callback: Optional[Callable[[float, np.ndarray], None]]
    ) -> None:
        """
        Set callback for position updates.

        Args:
            callback: Function(time, positions) called each control cycle.
        """
        self._check_connected()
        self._control_loop.set_pre_control_callback(callback)

    def set_control_callback(
        self, callback: Optional[Callable[[float, np.ndarray, np.ndarray], None]]
    ) -> None:
        """
        Set callback after control computation.

        Args:
            callback: Function(time, positions, torques) called each control cycle.
        """
        self._check_connected()
        self._control_loop.set_post_control_callback(callback)

    # ==================== Emergency Stop ====================

    def emergency_stop(self) -> None:
        """
        Trigger emergency stop.

        This immediately stops the control loop and turns off motors.
        """
        if self._emergency_stop:
            self._emergency_stop.trigger()
        elif self._can_driver:
            self._can_driver.servo_off()

    def reset_emergency_stop(self) -> None:
        """Reset emergency stop to allow operation again."""
        if self._emergency_stop:
            self._emergency_stop.reset()

    # ==================== Utility Methods ====================

    def get_fingertip_positions(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Get fingertip positions from forward kinematics.

        Returns:
            Tuple of (x, y, z) arrays, each with 4 elements.
        """
        self._check_connected()
        return self._bhand.get_fingertip_positions()

    def wait(self, seconds: float) -> None:
        """
        Wait for specified time while control loop continues.

        Args:
            seconds: Time to wait in seconds.
        """
        time.sleep(seconds)

    def __enter__(self):
        """Context manager entry."""
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.disconnect()
        return False

    def __repr__(self) -> str:
        status = "connected" if self._connected else "disconnected"
        return (
            f"AllegroHand(type={self._hand_type.name}, "
            f"hardware={self._hardware_type.name}, "
            f"channel={self._can_channel}, status={status})"
        )
