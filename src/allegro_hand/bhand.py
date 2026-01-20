"""
ctypes wrapper for the BHand library (libBHand.so).

This module provides Python bindings to the precompiled BHand grasp algorithm library.
"""

import ctypes
import logging
from ctypes import c_double, c_int, c_void_p, POINTER
from enum import IntEnum
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from allegro_hand.exceptions import AllegroBHandError

logger = logging.getLogger(__name__)

# Constants
NUM_FINGERS = 4
NUM_JOINTS_PER_FINGER = 4
NUM_JOINTS = NUM_FINGERS * NUM_JOINTS_PER_FINGER  # 16


class MotionType(IntEnum):
    """Motion types supported by BHand library."""

    NONE = 0  # Power off
    HOME = 1  # Go to home position
    GRASP_3 = 2  # Grasping using 3 fingers
    GRASP_4 = 3  # Grasping using 4 fingers
    PINCH_IT = 4  # Pinching using index finger and thumb
    PINCH_MT = 5  # Pinching using middle finger and thumb
    ENVELOP = 6  # Enveloping grasp
    JOINT_PD = 7  # Joint PD control
    POSE_PD = 8  # Custom pose PD control
    GRAVITY_COMP = 9  # Gravity compensation
    SAVE = 10  # Save current pose
    TYPE_A = 11  # Set hand type to A (non-geared)
    TYPE_B = 12  # Set hand type to B (geared)


class HandType(IntEnum):
    """Hand type (left or right)."""

    LEFT = 0
    RIGHT = 1


class HardwareType(IntEnum):
    """Hardware type (geared or non-geared)."""

    B_GEARED = 0
    A_NON_GEARED = 1


def _find_library() -> Path:
    """Find the BHand shared library."""
    # Check in package lib directory
    pkg_lib = Path(__file__).parent / "lib" / "libBHand.so"
    if pkg_lib.exists():
        return pkg_lib

    # Check system paths
    system_paths = [
        Path("/usr/local/lib/libBHand.so"),
        Path("/usr/lib/libBHand.so"),
    ]
    for path in system_paths:
        if path.exists():
            return path

    raise AllegroBHandError(
        "libBHand.so not found. Ensure it is installed or bundled with the package."
    )


class BHand:
    """
    Python wrapper for the BHand grasp algorithm library.

    This class wraps the C++ BHand class using ctypes, providing a Pythonic
    interface for computing grasp torques.
    """

    _lib: Optional[ctypes.CDLL] = None
    _lib_path: Optional[Path] = None

    @classmethod
    def _load_library(cls) -> ctypes.CDLL:
        """Load the BHand shared library (singleton)."""
        if cls._lib is None:
            cls._lib_path = _find_library()
            cls._lib = ctypes.CDLL(str(cls._lib_path))
            cls._setup_functions()
            logger.info(f"Loaded BHand library from {cls._lib_path}")
        return cls._lib

    @classmethod
    def _setup_functions(cls) -> None:
        """Set up ctypes function signatures."""
        lib = cls._lib

        # Factory functions
        lib.bhCreateLeftHand.argtypes = []
        lib.bhCreateLeftHand.restype = c_void_p

        lib.bhCreateRightHand.argtypes = []
        lib.bhCreateRightHand.restype = c_void_p

    def __init__(self, hand_type: HandType = HandType.RIGHT):
        """
        Initialize BHand wrapper.

        Args:
            hand_type: Whether this is a left or right hand.
        """
        self._lib = self._load_library()
        self._hand_type = hand_type

        # Create BHand instance
        if hand_type == HandType.LEFT:
            self._handle = self._lib.bhCreateLeftHand()
        else:
            self._handle = self._lib.bhCreateRightHand()

        if not self._handle:
            raise AllegroBHandError(f"Failed to create BHand instance for {hand_type.name} hand")

        # Set up method bindings for the instance
        self._setup_methods()

        # Allocate arrays for communication with C++
        self._q = (c_double * NUM_JOINTS)()
        self._q_des = (c_double * NUM_JOINTS)()
        self._tau = (c_double * NUM_JOINTS)()
        self._kp = (c_double * NUM_JOINTS)()
        self._kd = (c_double * NUM_JOINTS)()
        self._x = (c_double * NUM_FINGERS)()
        self._y = (c_double * NUM_FINGERS)()
        self._z = (c_double * NUM_FINGERS)()
        self._f = (c_double * NUM_FINGERS)()
        self._fx = (c_double * NUM_FINGERS)()
        self._fy = (c_double * NUM_FINGERS)()
        self._fz = (c_double * NUM_FINGERS)()
        self._R = (c_double * 9)()

        logger.debug(f"Created BHand instance for {hand_type.name} hand")

    def _setup_methods(self) -> None:
        """Set up ctypes method signatures for instance methods."""
        # We need to manually define the C++ method calls since ctypes
        # doesn't directly support C++ classes. We'll use the mangled names
        # or create wrapper functions.

        # For BHand, the methods are called on the object pointer.
        # We'll define helper methods that call through the vtable or use
        # the standard C++ calling convention.

        # Note: The BHand library exports C++ class methods. We need to call them
        # using the proper calling convention. Since this is a C++ class with
        # virtual methods, we need to be careful.

        # Actually, looking at the header, the class methods are not extern "C",
        # so we need to work with the mangled names or use a different approach.

        # For simplicity, let's define the methods we'll call:
        pass  # Methods will be called using ctypes with proper signatures

    def __del__(self):
        """Clean up BHand instance."""
        # Note: The BHand library doesn't expose a destroy function,
        # so we rely on the shared library's cleanup
        pass

    @property
    def hand_type(self) -> HandType:
        """Get the hand type."""
        return self._hand_type

    def set_hardware_type(self, hw_type: HardwareType) -> None:
        """
        Set the hardware type (geared or non-geared).

        Args:
            hw_type: Hardware type to set.
        """
        # Call BHand::GetType (yes, it's named GetType but sets the type)
        try:
            func = getattr(self._lib, "_ZN5BHand7GetTypeE13eHardwareType")
            func.argtypes = [c_void_p, c_int]
            func.restype = None
            func(self._handle, int(hw_type))
        except AttributeError:
            logger.warning("Could not find GetType method, trying alternative")
            # Try setting via motion type
            if hw_type == HardwareType.A_NON_GEARED:
                self.set_motion_type(MotionType.TYPE_A)
            else:
                self.set_motion_type(MotionType.TYPE_B)

    def set_time_interval(self, dt: float) -> None:
        """
        Set the control time interval.

        Args:
            dt: Time interval in seconds (e.g., 0.002 for 500Hz).
        """
        try:
            func = getattr(self._lib, "_ZN5BHand15SetTimeIntervalEd")
            func.argtypes = [c_void_p, c_double]
            func.restype = None
            func(self._handle, dt)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetTimeInterval: {e}")

    def get_time_interval(self) -> float:
        """Get the control time interval."""
        try:
            func = getattr(self._lib, "_ZN5BHand15GetTimeIntervalEv")
            func.argtypes = [c_void_p]
            func.restype = c_double
            return func(self._handle)
        except AttributeError:
            return 0.002  # Default

    def set_motion_type(self, motion_type: MotionType) -> None:
        """
        Set the motion type (grasp mode).

        Args:
            motion_type: Type of motion/grasp to execute.
        """
        try:
            func = getattr(self._lib, "_ZN5BHand13SetMotionTypeEi")
            func.argtypes = [c_void_p, c_int]
            func.restype = None
            func(self._handle, int(motion_type))
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetMotionType: {e}")

    def set_joint_position(self, positions: np.ndarray) -> None:
        """
        Set current joint positions (feedback from encoders).

        Args:
            positions: Array of 16 joint positions in radians.
        """
        if len(positions) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} positions, got {len(positions)}")

        for i in range(NUM_JOINTS):
            self._q[i] = float(positions[i])

        try:
            func = getattr(self._lib, "_ZN5BHand16SetJointPositionEPd")
            func.argtypes = [c_void_p, POINTER(c_double)]
            func.restype = None
            func(self._handle, self._q)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetJointPosition: {e}")

    def set_desired_position(self, positions: np.ndarray) -> None:
        """
        Set desired joint positions (for PD control modes).

        Args:
            positions: Array of 16 desired joint positions in radians.
        """
        if len(positions) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} positions, got {len(positions)}")

        for i in range(NUM_JOINTS):
            self._q_des[i] = float(positions[i])

        try:
            func = getattr(self._lib, "_ZN5BHand23SetJointDesiredPositionEPd")
            func.argtypes = [c_void_p, POINTER(c_double)]
            func.restype = None
            func(self._handle, self._q_des)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetJointDesiredPosition: {e}")

    def update_control(self, time: float) -> None:
        """
        Run one iteration of the control algorithm.

        This computes desired torques based on current state and motion type.

        Args:
            time: Current time in seconds.
        """
        try:
            func = getattr(self._lib, "_ZN5BHand13UpdateControlEd")
            func.argtypes = [c_void_p, c_double]
            func.restype = None
            func(self._handle, time)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call UpdateControl: {e}")

    def get_joint_torque(self) -> np.ndarray:
        """
        Get computed joint torques.

        Returns:
            Array of 16 joint torques.
        """
        try:
            func = getattr(self._lib, "_ZN5BHand14GetJointTorqueEPd")
            func.argtypes = [c_void_p, POINTER(c_double)]
            func.restype = None
            func(self._handle, self._tau)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call GetJointTorque: {e}")

        return np.array([self._tau[i] for i in range(NUM_JOINTS)])

    def get_fingertip_positions(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Get forward kinematics result for fingertips.

        Returns:
            Tuple of (x, y, z) arrays, each with 4 elements (one per finger).
        """
        try:
            func = getattr(self._lib, "_ZN5BHand11GetFKResultEPdS0_S0_")
            func.argtypes = [c_void_p, POINTER(c_double), POINTER(c_double), POINTER(c_double)]
            func.restype = None
            func(self._handle, self._x, self._y, self._z)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call GetFKResult: {e}")

        x = np.array([self._x[i] for i in range(NUM_FINGERS)])
        y = np.array([self._y[i] for i in range(NUM_FINGERS)])
        z = np.array([self._z[i] for i in range(NUM_FINGERS)])
        return x, y, z

    def set_gains(self, kp: np.ndarray, kd: np.ndarray) -> None:
        """
        Set PD control gains explicitly.

        Args:
            kp: Proportional gains (16 values).
            kd: Derivative gains (16 values).
        """
        if len(kp) != NUM_JOINTS or len(kd) != NUM_JOINTS:
            raise ValueError(f"Expected {NUM_JOINTS} gains each")

        for i in range(NUM_JOINTS):
            self._kp[i] = float(kp[i])
            self._kd[i] = float(kd[i])

        try:
            func = getattr(self._lib, "_ZN5BHand10SetGainsExEPdS0_")
            func.argtypes = [c_void_p, POINTER(c_double), POINTER(c_double)]
            func.restype = None
            func(self._handle, self._kp, self._kd)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetGainsEx: {e}")

    def set_grasping_force(self, forces: np.ndarray) -> None:
        """
        Set desired grasping forces for each finger.

        Args:
            forces: Array of 4 force values (one per finger).
        """
        if len(forces) != NUM_FINGERS:
            raise ValueError(f"Expected {NUM_FINGERS} forces")

        for i in range(NUM_FINGERS):
            self._f[i] = float(forces[i])

        try:
            func = getattr(self._lib, "_ZN5BHand16SetGraspingForceEPd")
            func.argtypes = [c_void_p, POINTER(c_double)]
            func.restype = None
            func(self._handle, self._f)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetGraspingForce: {e}")

    def set_envelop_torque_scalar(self, scalar: float = 1.0) -> None:
        """
        Set scalar for envelope grasp torque.

        Args:
            scalar: Multiplier for pre-computed grasping torque.
        """
        try:
            func = getattr(self._lib, "_ZN5BHand22SetEnvelopTorqueScalarEd")
            func.argtypes = [c_void_p, c_double]
            func.restype = None
            func(self._handle, scalar)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetEnvelopTorqueScalar: {e}")

    def set_orientation(self, roll: float, pitch: float, yaw: float) -> None:
        """
        Set palm orientation for gravity compensation.

        Args:
            roll: Roll angle in radians.
            pitch: Pitch angle in radians.
            yaw: Yaw angle in radians.
        """
        try:
            func = getattr(self._lib, "_ZN5BHand14SetOrientationEddd")
            func.argtypes = [c_void_p, c_double, c_double, c_double]
            func.restype = None
            func(self._handle, roll, pitch, yaw)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetOrientation: {e}")

    def set_motion_time(self, time: float) -> None:
        """
        Set motion time for home and joint PD motions.

        Args:
            time: Motion time in seconds.
        """
        try:
            func = getattr(self._lib, "_ZN5BHand13SetMotiontimeEd")
            func.argtypes = [c_void_p, c_double]
            func.restype = None
            func(self._handle, time)
        except AttributeError as e:
            raise AllegroBHandError(f"Failed to call SetMotiontime: {e}")
