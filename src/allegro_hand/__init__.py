"""
Allegro Hand Python Library

A Python library for controlling Allegro Hand V5 robotic hand without ROS dependencies.
"""

from allegro_hand.hand import AllegroHand
from allegro_hand.bhand import MotionType, HandType, HardwareType
from allegro_hand.exceptions import (
    AllegroError,
    AllegroConnectionError,
    AllegroCANError,
    AllegroBHandError,
    AllegroTimeoutError,
)

__version__ = "1.0.0"
__all__ = [
    "AllegroHand",
    "MotionType",
    "HandType",
    "HardwareType",
    "AllegroError",
    "AllegroConnectionError",
    "AllegroCANError",
    "AllegroBHandError",
    "AllegroTimeoutError",
]
