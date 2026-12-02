import math

from geomagic_esp32_grasper_bridge.position_mapping import (
    apply_deadband,
    map_clutch_position,
)


def map_position(x_m: float, y_m: float) -> tuple[float, float]:
    return map_clutch_position(
        stylus_x_m=x_m,
        stylus_y_m=y_m,
        reference_stylus_x_m=0.0,
        reference_stylus_y_m=0.0,
        reference_center_rad=0.0,
        reference_opening_rad=math.radians(20.0),
        orientation_sign=1.0,
        orientation_gain_rad_per_m=math.radians(600.0),
        opening_sign=-1.0,
        opening_gain_rad_per_m=math.radians(900.0),
        position_deadband_m=0.0,
        min_center_rad=math.radians(-25.0),
        max_center_rad=math.radians(30.0),
        max_opening_rad=math.radians(45.0),
    )


def test_left_right_changes_only_orientation() -> None:
    right_center, right_opening = map_position(0.01, 0.0)
    left_center, left_opening = map_position(-0.01, 0.0)

    assert math.isclose(right_center, math.radians(6.0))
    assert math.isclose(left_center, math.radians(-6.0))
    assert math.isclose(right_opening, math.radians(20.0))
    assert math.isclose(left_opening, math.radians(20.0))


def test_up_closes_and_down_opens() -> None:
    _, up_opening = map_position(0.0, 0.01)
    _, down_opening = map_position(0.0, -0.01)

    assert math.isclose(up_opening, math.radians(11.0))
    assert math.isclose(down_opening, math.radians(29.0))


def test_commands_are_bounded() -> None:
    center, opening = map_position(1.0, -1.0)

    assert math.isclose(center, math.radians(30.0))
    assert math.isclose(opening, math.radians(45.0))


def test_asymmetric_yaw_limit_is_applied() -> None:
    center, _ = map_position(-1.0, 0.0)

    assert math.isclose(center, math.radians(-25.0))


def test_deadband_is_continuous() -> None:
    assert apply_deadband(0.0004, 0.0005) == 0.0
    assert math.isclose(apply_deadband(0.0006, 0.0005), 0.0001)
    assert math.isclose(apply_deadband(-0.0006, 0.0005), -0.0001)
