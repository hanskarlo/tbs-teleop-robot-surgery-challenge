import math

import pytest

from geomagic_esp32_grasper_bridge.gripper_geometry import (
    constrain_differential_pose,
    validate_soft_limits,
)


def constrained_degrees(
    center_degrees: float,
    opening_degrees: float,
    min_center_degrees: float = -25.0,
    max_center_degrees: float = 80.0,
    max_opening_degrees: float = 160.0,
) -> tuple[float, float]:
    center, opening = constrain_differential_pose(
        math.radians(center_degrees),
        math.radians(opening_degrees),
        math.radians(min_center_degrees),
        math.radians(max_center_degrees),
        math.radians(max_opening_degrees),
    )
    return math.degrees(center), math.degrees(opening)


@pytest.mark.parametrize(
    ("center_degrees", "expected_opening_degrees"),
    [
        (0.0, 160.0),
        (45.0, 70.0),
        (80.0, 0.0),
        (-25.0, 110.0),
    ],
)
def test_center_priority_combined_envelope(
    center_degrees: float,
    expected_opening_degrees: float,
) -> None:
    center, opening = constrained_degrees(center_degrees, 160.0)

    assert math.isclose(center, center_degrees, abs_tol=1.0e-9)
    assert math.isclose(opening, expected_opening_degrees, abs_tol=1.0e-9)


def test_negative_opening_is_clamped_to_zero() -> None:
    center, opening = constrained_degrees(10.0, -20.0)

    assert math.isclose(center, 10.0, abs_tol=1.0e-9)
    assert opening == 0.0


def test_yaw_below_physical_input_limit_is_clamped() -> None:
    center, opening = constrained_degrees(-45.0, 160.0)

    assert math.isclose(center, -25.0, abs_tol=1.0e-9)
    assert math.isclose(opening, 110.0, abs_tol=1.0e-9)


def test_configured_maximum_opening_is_applied() -> None:
    center, opening = constrained_degrees(
        0.0,
        160.0,
        min_center_degrees=-25.0,
        max_center_degrees=45.0,
        max_opening_degrees=60.0,
    )

    assert center == 0.0
    assert math.isclose(opening, 60.0, abs_tol=1.0e-9)


@pytest.mark.parametrize(
    ("min_center_degrees", "max_center_degrees", "max_opening_degrees"),
    [
        (-80.001, 80.0, 160.0),
        (-25.0, 80.001, 160.0),
        (0.0, 0.0, 160.0),
        (-25.0, 80.0, 160.001),
        (-25.0, 80.0, -0.001),
    ],
)
def test_limits_outside_firmware_envelope_are_rejected(
    min_center_degrees: float,
    max_center_degrees: float,
    max_opening_degrees: float,
) -> None:
    with pytest.raises(ValueError):
        validate_soft_limits(
            math.radians(min_center_degrees),
            math.radians(max_center_degrees),
            math.radians(max_opening_degrees),
        )
