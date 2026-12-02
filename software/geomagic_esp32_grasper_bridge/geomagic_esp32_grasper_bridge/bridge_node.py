#!/usr/bin/env python3

"""
Map a Button-2 clutch pose stream to an ESP32 grasper.

Horizontal stylus position updates the tool centerline/yaw and vertical stylus
position updates jaw opening. Both degrees of freedom are sent together using
the ESP32 firmware command:

    pose <centerline_radians> <total_jaw_opening_radians>

The pose topic may arrive at 200 Hz, but serial writes are rate-limited and are
only produced when the desired pose changes. There is no periodic heartbeat.
"""

from __future__ import annotations

import math
import time
from typing import Optional

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
import serial
from serial import SerialException, SerialTimeoutException

from .gripper_geometry import (
    FIRMWARE_HARD_MAX_OPENING_DEGREES,
    FIRMWARE_HARD_SERVO_LIMIT_DEGREES,
    constrain_differential_pose,
    validate_soft_limits,
)
from .position_mapping import map_clutch_position


class GeomagicEsp32GrasperBridge(Node):
    """Map clutch-relative Phantom position to a dual-servo tool."""

    def __init__(self) -> None:
        super().__init__("geomagic_esp32_grasper_bridge")

        self.declare_parameter("jaw_command_topic", "")
        self.declare_parameter("pose_topic", (
            "/phantom_panda_teleop_node/gripper_haptic_pose"
        ))
        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("reconnect_interval_s", 1.0)
        self.declare_parameter("esp32_boot_delay_s", 3.0)

        self.declare_parameter("orientation_sign", 1.0)
        self.declare_parameter("orientation_gain_degrees_per_meter", 600.0)
        self.declare_parameter("opening_sign", -1.0)
        self.declare_parameter("opening_gain_degrees_per_meter", 900.0)
        self.declare_parameter(
            "min_center_degrees",
            -25.0,
        )
        self.declare_parameter(
            "max_center_degrees",
            FIRMWARE_HARD_SERVO_LIMIT_DEGREES,
        )
        self.declare_parameter(
            "max_opening_degrees",
            FIRMWARE_HARD_MAX_OPENING_DEGREES,
        )
        self.declare_parameter("center_deadband_degrees", 0.25)
        self.declare_parameter("opening_deadband_degrees", 0.25)
        self.declare_parameter("position_deadband_m", 0.0005)
        self.declare_parameter("position_filter_cutoff_hz", 5.0)
        self.declare_parameter("clutch_gap_s", 0.10)
        self.declare_parameter("max_serial_pose_rate_hz", 50.0)

        self.jaw_command_topic = str(
            self.get_parameter("jaw_command_topic").value
        )
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.serial_port = str(self.get_parameter("serial_port").value)
        self.baud_rate = int(self.get_parameter("baud_rate").value)
        self.reconnect_interval_s = float(
            self.get_parameter("reconnect_interval_s").value
        )
        self.esp32_boot_delay_s = float(
            self.get_parameter("esp32_boot_delay_s").value
        )

        self.orientation_sign = float(
            self.get_parameter("orientation_sign").value
        )
        self.orientation_gain_rad_per_m = math.radians(
            float(
                self.get_parameter(
                    "orientation_gain_degrees_per_meter"
                ).value
            )
        )
        self.opening_sign = float(self.get_parameter("opening_sign").value)
        self.opening_gain_rad_per_m = math.radians(
            float(
                self.get_parameter(
                    "opening_gain_degrees_per_meter"
                ).value
            )
        )
        self.min_center_rad = math.radians(
            float(self.get_parameter("min_center_degrees").value)
        )
        self.max_center_rad = math.radians(
            float(self.get_parameter("max_center_degrees").value)
        )
        self.max_opening_rad = math.radians(
            float(self.get_parameter("max_opening_degrees").value)
        )
        self.center_deadband_rad = math.radians(
            float(self.get_parameter("center_deadband_degrees").value)
        )
        self.opening_deadband_rad = math.radians(
            float(self.get_parameter("opening_deadband_degrees").value)
        )
        self.position_deadband_m = float(
            self.get_parameter("position_deadband_m").value
        )
        self.position_filter_cutoff_hz = float(
            self.get_parameter("position_filter_cutoff_hz").value
        )
        self.clutch_gap_s = float(self.get_parameter("clutch_gap_s").value)
        self.max_serial_pose_rate_hz = float(
            self.get_parameter("max_serial_pose_rate_hz").value
        )

        self._validate_parameters()

        # Firmware starts CLOSED at zero yaw. Each pose-stream session captures
        # the current stylus and gripper pose so clutching never causes a jump.
        self.desired_center_rad = 0.0
        self.desired_opening_rad = 0.0

        # gripper_haptic_pose exists only while Button 2 is engaged. A gap marks
        # the next sample as a new clutch session reference.
        self.last_pose_received_at: Optional[float] = None
        self.reference_stylus_x_m: Optional[float] = None
        self.reference_stylus_y_m: Optional[float] = None
        self.filtered_stylus_x_m: Optional[float] = None
        self.filtered_stylus_y_m: Optional[float] = None
        self.reference_tool_center_rad = 0.0
        self.reference_tool_opening_rad = 0.0

        # The newest desired pose replaces older unsent poses. This is important
        # when 200 Hz pose samples arrive faster than the serial rate limit.
        self.pose_dirty = False
        self.pose_dirty_reason = ""
        self.last_serial_pose_at = 0.0
        self.minimum_serial_pose_period_s = 1.0 / self.max_serial_pose_rate_hz

        self.serial_connection: Optional[serial.Serial] = None
        self.serial_ready_at = 0.0
        self.has_ever_connected = False
        self.next_reconnect_at = 0.0
        self.receive_buffer = bytearray()

        self.last_invalid_position_warning_at = 0.0

        self.jaw_command_subscription = None
        if self.jaw_command_topic:
            self.jaw_command_subscription = self.create_subscription(
                Bool,
                self.jaw_command_topic,
                self.jaw_command_callback,
                10,
            )
        self.pose_subscription = self.create_subscription(
            PoseStamped,
            self.pose_topic,
            self.pose_callback,
            qos_profile_sensor_data,
        )

        # The timer maintains the connection, drains ESP32 diagnostics and sends
        # changed poses. It never sends an unchanged-state heartbeat.
        timer_period = min(0.05, self.minimum_serial_pose_period_s)
        self.maintenance_timer = self.create_timer(
            timer_period,
            self.maintenance_callback,
        )

        if self.jaw_command_topic:
            self.get_logger().info(
                f"Listening for optional jaw commands on "
                f"{self.jaw_command_topic}."
            )
        self.get_logger().info(
            f"Listening for the Button 2 gripper-clutch pose stream on "
            f"{self.pose_topic}."
        )
        self.get_logger().info(
            "Position mapping: left/right -> yaw "
            f"({math.degrees(self.orientation_gain_rad_per_m):.1f} deg/m), "
            "up/down -> close/open "
            f"({math.degrees(self.opening_gain_rad_per_m):.1f} deg/m); "
            "yaw input envelope="
            f"[{math.degrees(self.min_center_rad):.1f}, "
            f"{math.degrees(self.max_center_rad):.1f}] deg, "
            f"maximum requested opening="
            f"{math.degrees(self.max_opening_rad):.1f} deg."
        )
        self.get_logger().info(
            "The first pose of every Button 2 press is reference-only; "
            "release holds the current gripper pose."
        )

    def _validate_parameters(self) -> None:
        if self.baud_rate <= 0:
            raise ValueError("baud_rate must be greater than zero")
        if self.reconnect_interval_s <= 0.0:
            raise ValueError("reconnect_interval_s must be greater than zero")
        if self.esp32_boot_delay_s < 0.0:
            raise ValueError("esp32_boot_delay_s cannot be negative")
        if self.orientation_sign not in {-1.0, 1.0}:
            raise ValueError("orientation_sign must be either -1.0 or 1.0")
        if self.opening_sign not in {-1.0, 1.0}:
            raise ValueError("opening_sign must be either -1.0 or 1.0")
        if self.orientation_gain_rad_per_m <= 0.0:
            raise ValueError(
                "orientation_gain_degrees_per_meter must be greater than zero"
            )
        if self.opening_gain_rad_per_m <= 0.0:
            raise ValueError(
                "opening_gain_degrees_per_meter must be greater than zero"
            )
        validate_soft_limits(
            self.min_center_rad,
            self.max_center_rad,
            self.max_opening_rad,
        )
        if self.center_deadband_rad < 0.0:
            raise ValueError("center_deadband_degrees cannot be negative")
        if self.opening_deadband_rad < 0.0:
            raise ValueError("opening_deadband_degrees cannot be negative")
        if self.position_deadband_m < 0.0:
            raise ValueError("position_deadband_m cannot be negative")
        if self.position_filter_cutoff_hz <= 0.0:
            raise ValueError(
                "position_filter_cutoff_hz must be greater than zero"
            )
        if self.clutch_gap_s <= 0.0:
            raise ValueError("clutch_gap_s must be greater than zero")
        if self.max_serial_pose_rate_hz <= 0.0:
            raise ValueError("max_serial_pose_rate_hz must be greater than zero")

    def jaw_command_callback(self, message: Bool) -> None:
        """Apply an optional external jaw command without changing yaw."""
        requested_opening = 0.0 if message.data else self.max_opening_rad
        if math.isclose(
            requested_opening,
            self.desired_opening_rad,
            abs_tol=1.0e-12,
        ):
            return

        self.desired_opening_rad = requested_opening
        # Make the next clutch sample a fresh no-jump reference around the
        # externally selected opening.
        self.last_pose_received_at = None
        self.mark_pose_dirty("teleop jaw command")
        self.get_logger().info(
            "Received teleop jaw command; requested jaw state is "
            f"{'CLOSED' if message.data else 'OPEN'} while preserving yaw "
            f"{math.degrees(self.desired_center_rad):+.2f} deg."
        )

    def pose_callback(self, message: PoseStamped) -> None:
        """Map clutch-relative X/Y position to grasper yaw/jaw opening."""
        now = time.monotonic()
        stylus_x_m = message.pose.position.x
        stylus_y_m = message.pose.position.y
        if not math.isfinite(stylus_x_m) or not math.isfinite(stylus_y_m):
            if now - self.last_invalid_position_warning_at >= 5.0:
                self.get_logger().warning(
                    "Ignoring gripper-clutch pose with a non-finite X/Y "
                    "position."
                )
                self.last_invalid_position_warning_at = now
            return

        previous_pose_received_at = self.last_pose_received_at
        new_clutch_session = (
            previous_pose_received_at is None
            or now - previous_pose_received_at > self.clutch_gap_s
        )
        self.last_pose_received_at = now

        if (
            new_clutch_session
            or self.reference_stylus_x_m is None
            or self.reference_stylus_y_m is None
            or self.filtered_stylus_x_m is None
            or self.filtered_stylus_y_m is None
        ):
            self.reference_stylus_x_m = stylus_x_m
            self.reference_stylus_y_m = stylus_y_m
            self.filtered_stylus_x_m = stylus_x_m
            self.filtered_stylus_y_m = stylus_y_m
            self.reference_tool_center_rad = self.desired_center_rad
            self.reference_tool_opening_rad = self.desired_opening_rad
            self.get_logger().info(
                "Button 2 clutch stream started; captured a no-jump "
                f"reference at yaw "
                f"{math.degrees(self.desired_center_rad):+.2f} deg and "
                f"opening {math.degrees(self.desired_opening_rad):.2f} deg."
            )
            return

        assert previous_pose_received_at is not None
        dt = max(0.0, now - previous_pose_received_at)
        filter_alpha = 1.0 - math.exp(
            -2.0 * math.pi * self.position_filter_cutoff_hz * dt
        )
        self.filtered_stylus_x_m += filter_alpha * (
            stylus_x_m - self.filtered_stylus_x_m
        )
        self.filtered_stylus_y_m += filter_alpha * (
            stylus_y_m - self.filtered_stylus_y_m
        )

        requested_center, requested_opening = map_clutch_position(
            stylus_x_m=self.filtered_stylus_x_m,
            stylus_y_m=self.filtered_stylus_y_m,
            reference_stylus_x_m=self.reference_stylus_x_m,
            reference_stylus_y_m=self.reference_stylus_y_m,
            reference_center_rad=self.reference_tool_center_rad,
            reference_opening_rad=self.reference_tool_opening_rad,
            orientation_sign=self.orientation_sign,
            orientation_gain_rad_per_m=self.orientation_gain_rad_per_m,
            opening_sign=self.opening_sign,
            opening_gain_rad_per_m=self.opening_gain_rad_per_m,
            position_deadband_m=self.position_deadband_m,
            min_center_rad=self.min_center_rad,
            max_center_rad=self.max_center_rad,
            max_opening_rad=self.max_opening_rad,
        )

        if (
            abs(requested_center - self.desired_center_rad)
            < self.center_deadband_rad
            and abs(requested_opening - self.desired_opening_rad)
            < self.opening_deadband_rad
        ):
            return

        self.desired_center_rad = requested_center
        self.desired_opening_rad = requested_opening
        self.mark_pose_dirty("stylus position update")

    def mark_pose_dirty(self, reason: str) -> None:
        """Retain only the newest desired full grasper pose."""
        self.pose_dirty = True
        self.pose_dirty_reason = reason

    def maintenance_callback(self) -> None:
        """Maintain serial connectivity and send changed full-pose commands."""
        now = time.monotonic()
        self.ensure_serial_connected(now)
        self.drain_serial_output()
        self.try_send_pose(now)

    def ensure_serial_connected(self, now: float) -> bool:
        connection = self.serial_connection
        if connection is not None and connection.is_open:
            return True
        if now < self.next_reconnect_at:
            return False

        try:
            reconnecting = self.has_ever_connected
            self.serial_connection = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud_rate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.0,
                write_timeout=0.2,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
            self.serial_ready_at = now + self.esp32_boot_delay_s
            self.receive_buffer.clear()
            self.get_logger().info(
                f"Opened {self.serial_port} at {self.baud_rate} baud; "
                f"waiting {self.esp32_boot_delay_s:.1f} s for ESP32 startup."
            )

            # The firmware establishes CLOSED/zero-yaw on the first connection.
            # After a later USB reconnect, resend the current complete desired
            # pose once so jaw opening and yaw are both synchronized.
            if reconnecting:
                self.mark_pose_dirty("serial reconnect resynchronization")
                self.get_logger().warning(
                    "Serial reconnected; current yaw and jaw state will be "
                    "sent once after the ESP32 boot delay."
                )

            self.has_ever_connected = True
            return True
        except (SerialException, OSError) as error:
            self.serial_connection = None
            self.next_reconnect_at = now + self.reconnect_interval_s
            self.get_logger().warning(
                f"Cannot open {self.serial_port}: {error}. Retrying in "
                f"{self.reconnect_interval_s:.1f} s."
            )
            return False

    def try_send_pose(self, now: float) -> None:
        if not self.pose_dirty:
            return
        if now - self.last_serial_pose_at < self.minimum_serial_pose_period_s:
            return
        if not self.ensure_serial_connected(now):
            return
        if now < self.serial_ready_at:
            return

        safe_center_rad, safe_opening_rad = constrain_differential_pose(
            self.desired_center_rad,
            self.desired_opening_rad,
            self.min_center_rad,
            self.max_center_rad,
            self.max_opening_rad,
        )
        command = (
            f"pose {safe_center_rad:.6f} "
            f"{safe_opening_rad:.6f}\n"
        ).encode("ascii")

        try:
            assert self.serial_connection is not None
            bytes_written = self.serial_connection.write(command)
            self.serial_connection.flush()
            if bytes_written != len(command):
                raise SerialTimeoutException(
                    f"wrote {bytes_written} of {len(command)} bytes"
                )

            reason = self.pose_dirty_reason
            self.pose_dirty = False
            self.pose_dirty_reason = ""
            self.last_serial_pose_at = now

            if reason != "stylus position update":
                self.get_logger().info(
                    f"Sent pose for {reason}: yaw="
                    f"{math.degrees(safe_center_rad):+.2f} deg, "
                    f"safe opening={math.degrees(safe_opening_rad):.2f} deg "
                    f"(requested "
                    f"{math.degrees(self.desired_opening_rad):.2f} deg)."
                )
            else:
                self.get_logger().debug(
                    f"Sent yaw {math.degrees(safe_center_rad):+.2f} deg, "
                    f"safe opening={math.degrees(safe_opening_rad):.2f} deg."
                )
        except (SerialException, SerialTimeoutException, OSError) as error:
            self.get_logger().error(f"Serial write failed: {error}")
            self.close_serial()
            self.next_reconnect_at = now + self.reconnect_interval_s

    def drain_serial_output(self) -> None:
        """Read and log ESP32 diagnostic lines without blocking."""
        connection = self.serial_connection
        if connection is None or not connection.is_open:
            return

        try:
            waiting = connection.in_waiting
            if waiting <= 0:
                return
            self.receive_buffer.extend(connection.read(waiting))

            while b"\n" in self.receive_buffer:
                raw_line, _, remainder = self.receive_buffer.partition(b"\n")
                self.receive_buffer = bytearray(remainder)
                line = raw_line.rstrip(b"\r").decode(
                    "utf-8",
                    errors="replace",
                )
                if line:
                    self.get_logger().info(f"[ESP32] {line}")
        except (SerialException, OSError) as error:
            self.get_logger().error(f"Serial read failed: {error}")
            self.close_serial()
            self.next_reconnect_at = (
                time.monotonic() + self.reconnect_interval_s
            )

    def close_serial(self) -> None:
        connection = self.serial_connection
        self.serial_connection = None
        self.serial_ready_at = 0.0
        if connection is None:
            return
        try:
            if connection.is_open:
                connection.close()
        except (SerialException, OSError):
            pass

    def destroy_node(self) -> bool:
        # No shutdown pose is sent. The servo controller holds its last target.
        self.close_serial()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GeomagicEsp32GrasperBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
