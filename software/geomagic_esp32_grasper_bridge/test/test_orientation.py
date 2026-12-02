import math

from geomagic_esp32_grasper_bridge.orientation import (
    quaternion_rotation_component,
    shortest_angular_distance,
)


def test_identity_has_zero_yaw() -> None:
    assert quaternion_rotation_component(0.0, 0.0, 0.0, 1.0, "yaw") == 0.0


def test_positive_twenty_degree_yaw() -> None:
    half_angle = math.radians(10.0)
    yaw = quaternion_rotation_component(
        0.0,
        0.0,
        math.sin(half_angle),
        math.cos(half_angle),
        "yaw",
    )
    assert math.isclose(yaw, math.radians(20.0), abs_tol=1.0e-9)


def test_shortest_distance_crosses_wrap_boundary() -> None:
    result = shortest_angular_distance(
        math.radians(179.0),
        math.radians(-179.0),
    )
    assert math.isclose(result, math.radians(2.0), abs_tol=1.0e-9)
