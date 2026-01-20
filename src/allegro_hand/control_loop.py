"""
Control loop for Allegro Hand.

This module implements the real-time control loop that runs at approximately 500Hz,
reading joint positions and sending torque commands.
"""

import logging
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from allegro_hand.bhand import BHand, MotionType, NUM_JOINTS
from allegro_hand.can_driver import AllegroCANDriver

logger = logging.getLogger(__name__)

# Default control parameters
DEFAULT_CONTROL_FREQUENCY = 500.0  # Hz
DEFAULT_CONTROL_PERIOD = 1.0 / DEFAULT_CONTROL_FREQUENCY  # 2ms


@dataclass
class ControlLoopStats:
    """Statistics about control loop performance."""

    iterations: int = 0
    total_time: float = 0.0
    min_period: float = float("inf")
    max_period: float = 0.0
    avg_period: float = 0.0
    missed_deadlines: int = 0

    def update(self, period: float, target_period: float) -> None:
        """Update statistics with new iteration data."""
        self.iterations += 1
        self.total_time += period
        self.min_period = min(self.min_period, period)
        self.max_period = max(self.max_period, period)
        self.avg_period = self.total_time / self.iterations
        if period > target_period * 1.5:  # 50% overrun threshold
            self.missed_deadlines += 1

    def reset(self) -> None:
        """Reset statistics."""
        self.iterations = 0
        self.total_time = 0.0
        self.min_period = float("inf")
        self.max_period = 0.0
        self.avg_period = 0.0
        self.missed_deadlines = 0


class ControlLoop:
    """
    Real-time control loop for Allegro Hand.

    This class manages the control loop thread that:
    1. Reads joint positions from CAN at ~500Hz
    2. Runs the BHand control algorithm
    3. Sends torque commands to the hand

    The loop timing is variable (not hard real-time) but aims for
    approximately 500Hz operation.
    """

    def __init__(
        self,
        can_driver: AllegroCANDriver,
        bhand: BHand,
        frequency: float = DEFAULT_CONTROL_FREQUENCY,
    ):
        """
        Initialize control loop.

        Args:
            can_driver: CAN driver instance for hardware communication.
            bhand: BHand instance for control algorithm.
            frequency: Target control frequency in Hz (default: 500).
        """
        self.can_driver = can_driver
        self.bhand = bhand
        self.frequency = frequency
        self.period = 1.0 / frequency

        # Thread control
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._lock = threading.Lock()

        # State
        self._current_positions = np.zeros(NUM_JOINTS)
        self._current_velocities = np.zeros(NUM_JOINTS)
        self._previous_positions = np.zeros(NUM_JOINTS)
        self._desired_torques = np.zeros(NUM_JOINTS)
        self._start_time = 0.0
        self._current_time = 0.0

        # Statistics
        self._stats = ControlLoopStats()

        # Callbacks
        self._pre_control_callback: Optional[Callable[[float, np.ndarray], None]] = None
        self._post_control_callback: Optional[Callable[[float, np.ndarray, np.ndarray], None]] = (
            None
        )

        # Velocity filter coefficient (low-pass)
        self._velocity_filter_alpha = 0.3

        # Configure BHand timing
        self.bhand.set_time_interval(self.period)

    @property
    def running(self) -> bool:
        """Check if control loop is running."""
        return self._running

    @property
    def stats(self) -> ControlLoopStats:
        """Get control loop statistics."""
        return self._stats

    @property
    def current_positions(self) -> np.ndarray:
        """Get current joint positions (thread-safe copy)."""
        with self._lock:
            return self._current_positions.copy()

    @property
    def current_velocities(self) -> np.ndarray:
        """Get current joint velocities (thread-safe copy)."""
        with self._lock:
            return self._current_velocities.copy()

    @property
    def current_torques(self) -> np.ndarray:
        """Get current desired torques (thread-safe copy)."""
        with self._lock:
            return self._desired_torques.copy()

    @property
    def elapsed_time(self) -> float:
        """Get elapsed time since control loop started."""
        if self._start_time == 0:
            return 0.0
        return time.time() - self._start_time

    def set_pre_control_callback(
        self, callback: Optional[Callable[[float, np.ndarray], None]]
    ) -> None:
        """
        Set callback to run before control computation.

        Args:
            callback: Function(time, positions) called before BHand update.
        """
        self._pre_control_callback = callback

    def set_post_control_callback(
        self, callback: Optional[Callable[[float, np.ndarray, np.ndarray], None]]
    ) -> None:
        """
        Set callback to run after control computation.

        Args:
            callback: Function(time, positions, torques) called after BHand update.
        """
        self._post_control_callback = callback

    def start(self) -> None:
        """Start the control loop thread."""
        if self._running:
            logger.warning("Control loop already running")
            return

        self._running = True
        self._start_time = time.time()
        self._stats.reset()

        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

        logger.info(f"Control loop started at {self.frequency:.1f} Hz")

    def stop(self, timeout: float = 1.0) -> None:
        """
        Stop the control loop thread.

        Args:
            timeout: Maximum time to wait for thread to stop.
        """
        if not self._running:
            return

        self._running = False

        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=timeout)
            if self._thread.is_alive():
                logger.warning("Control loop thread did not stop cleanly")

        self._thread = None
        logger.info(
            f"Control loop stopped. Stats: {self._stats.iterations} iterations, "
            f"avg period: {self._stats.avg_period * 1000:.2f}ms, "
            f"missed: {self._stats.missed_deadlines}"
        )

    def _control_loop(self) -> None:
        """Main control loop (runs in separate thread)."""
        last_time = time.time()

        while self._running:
            loop_start = time.time()

            try:
                # Process incoming CAN messages (read positions)
                self.can_driver.process_messages(timeout=0.0001, max_messages=50)

                # Get current time relative to start
                self._current_time = loop_start - self._start_time

                # Update state from CAN driver
                with self._lock:
                    new_positions = self.can_driver.state.positions.copy()

                    # Compute velocity (filtered)
                    dt = loop_start - last_time
                    if dt > 0:
                        raw_velocity = (new_positions - self._previous_positions) / dt
                        self._current_velocities = (
                            self._velocity_filter_alpha * raw_velocity
                            + (1 - self._velocity_filter_alpha) * self._current_velocities
                        )

                    self._previous_positions = self._current_positions.copy()
                    self._current_positions = new_positions

                # Pre-control callback
                if self._pre_control_callback:
                    self._pre_control_callback(self._current_time, self._current_positions)

                # Run BHand control algorithm
                self.bhand.set_joint_position(self._current_positions)
                self.bhand.update_control(self._current_time)

                with self._lock:
                    self._desired_torques = self.bhand.get_joint_torque()

                # Post-control callback
                if self._post_control_callback:
                    self._post_control_callback(
                        self._current_time,
                        self._current_positions,
                        self._desired_torques,
                    )

                # Send torques to hand
                self._send_torques()

                # Update timing
                last_time = loop_start

            except Exception as e:
                logger.error(f"Error in control loop: {e}")

            # Sleep to maintain target frequency
            elapsed = time.time() - loop_start
            sleep_time = self.period - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

            # Update statistics
            actual_period = time.time() - loop_start
            self._stats.update(actual_period, self.period)

    def _send_torques(self) -> None:
        """Convert and send torques to CAN."""
        # Apply torque conversion (from BHand to PWM)
        # BHand outputs torques, we need to convert to PWM values
        # The conversion factor is from AllegroHandDrv::setTorque
        pwm_torques = np.zeros(NUM_JOINTS)

        for finger_idx in range(4):
            for joint_idx in range(4):
                i = finger_idx * 4 + joint_idx
                # Convert torque to PWM: torque * 1.43 * 1000
                pwm = self._desired_torques[i] * 1.43 * 1000

                # Clamp to valid PWM range
                pwm = np.clip(pwm, -240, 240)
                pwm_torques[i] = pwm

        # Apply gear ratio compensation for Type B (geared) hands
        # Joints 1, 5, 9 have 0.5x multiplier
        # This is handled by the BHand library based on hardware type

        self.can_driver.set_torques(pwm_torques)

    def set_motion_type(self, motion_type: MotionType) -> None:
        """
        Set the motion type (grasp mode).

        Thread-safe method to change motion type while loop is running.

        Args:
            motion_type: New motion type to set.
        """
        with self._lock:
            self.bhand.set_motion_type(motion_type)
        logger.debug(f"Motion type set to {motion_type.name}")

    def set_desired_positions(self, positions: np.ndarray) -> None:
        """
        Set desired joint positions for PD control modes.

        Thread-safe method to update target positions.

        Args:
            positions: Array of 16 desired positions in radians.
        """
        if len(positions) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} positions, got {len(positions)}")

        with self._lock:
            self.bhand.set_desired_position(positions)


class EmergencyStop:
    """
    Emergency stop handler for the control loop.

    This class provides a mechanism to immediately stop the hand
    in case of emergency.
    """

    def __init__(self, control_loop: ControlLoop, can_driver: AllegroCANDriver):
        """
        Initialize emergency stop handler.

        Args:
            control_loop: Control loop instance.
            can_driver: CAN driver instance.
        """
        self.control_loop = control_loop
        self.can_driver = can_driver
        self._triggered = False

    @property
    def triggered(self) -> bool:
        """Check if emergency stop has been triggered."""
        return self._triggered

    def trigger(self) -> None:
        """Trigger emergency stop."""
        if self._triggered:
            return

        logger.warning("EMERGENCY STOP TRIGGERED")
        self._triggered = True

        # Stop control loop
        self.control_loop.stop(timeout=0.5)

        # Send zero torques
        zero_torques = np.zeros(NUM_JOINTS)
        self.can_driver.set_torques(zero_torques)

        # Turn off servos
        self.can_driver.servo_off()

    def reset(self) -> None:
        """Reset emergency stop (allow operation again)."""
        self._triggered = False
        logger.info("Emergency stop reset")
