"""
Exception classes for Allegro Hand library.
"""


class AllegroError(Exception):
    """Base exception for all Allegro Hand errors."""

    pass


class AllegroConnectionError(AllegroError):
    """Raised when connection to the hand fails."""

    pass


class AllegroCANError(AllegroError):
    """Raised when CAN communication fails."""

    pass


class AllegroBHandError(AllegroError):
    """Raised when BHand library operations fail."""

    pass


class AllegroTimeoutError(AllegroError):
    """Raised when an operation times out."""

    pass


class AllegroStateError(AllegroError):
    """Raised when hand is in an invalid state for the requested operation."""

    pass
