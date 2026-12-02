"""Pure clutch-relative position mapping for the ESP32 grasper bridge."""

from __future__ import annotations

import math

from .orientation import clamp


def apply_deadband(value: float, deadband: float) -> float:
    """Remove a symmetric deadband without adding a step at its boundary."""
    magnitude = abs(value)
    if magnitude <= deadband:
        return 0.0
    return math.copysign(magnitude - deadband, value)


def map_clutch_position(
    *,
    stylus_x_m: float,
    stylus_y_m: float,
    reference_stylus_x_m: float,
    reference_stylus_y_m: float,
    reference_center_rad: float,
    reference_opening_rad: float,
    orientation_sign: float,
    orientation_gain_rad_per_m: float,
    opening_sign: float,
    opening_gain_rad_per_m: float,
    position_deadband_m: float,
    min_center_rad: float,
    max_center_rad: float,
    max_opening_rad: float,
) -> tuple[float, float]:
    """Return bounded yaw and jaw opening from a clutch-relative X/Y pose."""
    horizontal_delta_m = apply_deadband(
        stylus_x_m - reference_stylus_x_m,
        position_deadband_m,
    )
    vertical_delta_m = apply_deadband(
        stylus_y_m - reference_stylus_y_m,
        position_deadband_m,
    )

    center_rad = clamp(
        reference_center_rad
        + orientation_sign
        * orientation_gain_rad_per_m
        * horizontal_delta_m,
        min_center_rad,
        max_center_rad,
    )
    opening_rad = clamp(
        reference_opening_rad
        + opening_sign * opening_gain_rad_per_m * vertical_delta_m,
        0.0,
        max_opening_rad,
    )
    return center_rad, opening_rad
