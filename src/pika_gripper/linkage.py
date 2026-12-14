"""Offset slider-crank kinematics between motor angle and fingertip opening."""

import math

MAX_OPENING_M = 0.090
"""Maximum commandable fingertip opening in metres."""

_CRANK_M = 0.0325
_ROD_M = 0.058
_OFFSET_M = 0.01456
_CRANK_ANGLE_CLOSED_RAD = math.radians(180.0 - 43.99)
# Bisection upper bound, past the motor angle at MAX_OPENING_M (1.5404 rad).
_MAX_ANGLE_RAD = 1.6


def _finger_travel_m(angle_rad: float) -> float:
    crank_angle = _CRANK_ANGLE_CLOSED_RAD - angle_rad
    height = _CRANK_M * math.sin(crank_angle)
    reach = math.sqrt(_ROD_M**2 - (height - _OFFSET_M) ** 2)
    return reach + _CRANK_M * math.cos(crank_angle)


_FINGER_TRAVEL_CLOSED_M = _finger_travel_m(0.0)


def opening_from_angle(angle_rad: float) -> float:
    """Computes fingertip opening from motor angle.

    Args:
        angle_rad: Motor angle in radians (0 when closed).

    Returns:
        Fingertip opening in metres.
    """
    return (_finger_travel_m(angle_rad) - _FINGER_TRAVEL_CLOSED_M) * 2


def angle_from_opening(opening_m: float) -> float:
    """Computes motor angle from fingertip opening via bisection.

    Args:
        opening_m: Target opening in metres; clamped to [0, MAX_OPENING_M].

    Returns:
        Motor angle in radians.
    """
    target_m = min(max(opening_m, 0.0), MAX_OPENING_M)
    low, high = 0.0, _MAX_ANGLE_RAD
    # Opening is strictly increasing with angle on [0, _MAX_ANGLE_RAD].
    for _ in range(40):
        middle = (low + high) / 2
        if opening_from_angle(middle) < target_m:
            low = middle
        else:
            high = middle
    return (low + high) / 2
