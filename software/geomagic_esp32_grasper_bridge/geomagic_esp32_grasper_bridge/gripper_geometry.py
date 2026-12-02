"""Safety-limit helpers for the differential two-servo grasper."""

from __future__ import annotations

import math


# These constants mirror the final safety backstop compiled into the ESP32.
# ROS parameters may select a smaller operating envelope, but never a larger
# one.
FIRMWARE_HARD_SERVO_LIMIT_DEGREES = 80.0
FIRMWARE_HARD_MAX_OPENING_DEGREES = (
    2.0 * FIRMWARE_HARD_SERVO_LIMIT_DEGREES
)
FIRMWARE_HARD_SERVO_LIMIT_RADIANS = math.radians(
    FIRMWARE_HARD_SERVO_LIMIT_DEGREES
)
FIRMWARE_HARD_MAX_OPENING_RADIANS = math.radians(
    FIRMWARE_HARD_MAX_OPENING_DEGREES
)


def validate_soft_limits(
    min_center_radians: float,
    max_center_radians: float,
    max_opening_radians: float,
) -> None:
    """Validate an asymmetric ROS yaw envelope against firmware limits."""

    if (
        not math.isfinite(min_center_radians)
        or min_center_radians < -FIRMWARE_HARD_SERVO_LIMIT_RADIANS
    ):
        raise ValueError("min_center_degrees must be in [-80, 80)")

    if (
        not math.isfinite(max_center_radians)
        or max_center_radians > FIRMWARE_HARD_SERVO_LIMIT_RADIANS
    ):
        raise ValueError("max_center_degrees must be in (-80, 80]")

    if min_center_radians >= max_center_radians:
        raise ValueError(
            "min_center_degrees must be less than max_center_degrees"
        )

    if (
        not math.isfinite(max_opening_radians)
        or not 0.0 <= max_opening_radians
        <= FIRMWARE_HARD_MAX_OPENING_RADIANS
    ):
        raise ValueError(
            "max_opening_degrees must be in [0, 160]"
        )


def constrain_differential_pose(
    requested_center_radians: float,
    requested_opening_radians: float,
    min_center_radians: float,
    max_center_radians: float,
    max_opening_radians: float,
) -> tuple[float, float]:
    """Apply a center-priority differential-servo safety envelope.

    The two logical servo angles are ``center - opening/2`` and
    ``center + opening/2``. Limiting their magnitudes is therefore equivalent
    to ``abs(center) + opening/2 <= 80 deg``. The yaw target is additionally
    constrained to the configured asymmetric input interval.
    """

    safe_center = max(
        min_center_radians,
        min(requested_center_radians, max_center_radians),
    )
    requested_opening = max(
        0.0,
        min(requested_opening_radians, max_opening_radians),
    )
    maximum_opening_at_center = 2.0 * (
        FIRMWARE_HARD_SERVO_LIMIT_RADIANS - abs(safe_center)
    )
    safe_opening = min(requested_opening, maximum_opening_at_center)
    return safe_center, safe_opening
