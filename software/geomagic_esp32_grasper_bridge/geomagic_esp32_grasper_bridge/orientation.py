"""Quaternion and angle helpers with no ROS dependencies."""

from __future__ import annotations

import math


def clamp(value: float, minimum: float, maximum: float) -> float:
    """Clamp *value* to the inclusive interval [minimum, maximum]."""
    return max(minimum, min(value, maximum))


def normalize_angle(angle_radians: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle_radians + math.pi) % (2.0 * math.pi) - math.pi


def shortest_angular_distance(from_angle: float, to_angle: float) -> float:
    """Return the signed shortest rotation from one angle to another."""
    return normalize_angle(to_angle - from_angle)


def quaternion_to_euler(
    x: float,
    y: float,
    z: float,
    w: float,
) -> tuple[float, float, float]:
    """
    Return intrinsic roll, pitch and yaw in radians.

    The result follows the conventional ROS fixed-axis interpretation:
    roll about X, pitch about Y and yaw about Z.
    """
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("quaternion norm is zero or non-finite")

    x /= norm
    y /= norm
    z /= norm
    w /= norm

    sin_roll_cos_pitch = 2.0 * (w * x + y * z)
    cos_roll_cos_pitch = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll_cos_pitch, cos_roll_cos_pitch)

    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(clamp(sin_pitch, -1.0, 1.0))

    sin_yaw_cos_pitch = 2.0 * (w * z + x * y)
    cos_yaw_cos_pitch = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw_cos_pitch, cos_yaw_cos_pitch)

    return roll, pitch, yaw


def quaternion_rotation_component(
    x: float,
    y: float,
    z: float,
    w: float,
    axis: str,
) -> float:
    """Extract roll, pitch or yaw from a quaternion."""
    roll, pitch, yaw = quaternion_to_euler(x, y, z, w)
    components = {"roll": roll, "pitch": pitch, "yaw": yaw}
    try:
        return components[axis]
    except KeyError as error:
        raise ValueError("axis must be 'roll', 'pitch', or 'yaw'") from error
