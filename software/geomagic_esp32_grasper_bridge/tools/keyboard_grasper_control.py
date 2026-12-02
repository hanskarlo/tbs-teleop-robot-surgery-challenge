#!/usr/bin/env python3
"""Keyboard teleoperation for the ESP32 differential grasper.

The script sends centerline and total jaw-opening radians to the firmware.
Targets advance at 10 degrees per second only while a mapped key is held.
"""

from __future__ import annotations

import argparse
import math
import threading
import time

import serial
from pynput import keyboard
from serial import SerialException
from serial.tools import list_ports


RATE_DEGREES_PER_SECOND = 10.0
UPDATE_PERIOD_SECONDS = 0.05
MIN_CENTER_DEGREES = -80.0
MAX_CENTER_DEGREES = 80.0
MIN_OPENING_DEGREES = 0.0
MAX_OPENING_DEGREES = 160.0


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(value, maximum))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Control gripper centerline and jaw opening from the keyboard."
    )
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--boot-delay",
        type=float,
        default=3.0,
        help="Seconds to wait after opening the ESP32 serial port",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    available_ports = list(list_ports.comports())
    available_names = {port.device.upper() for port in available_ports}
    if args.port.upper() not in available_names:
        print(f"Serial port {args.port} is not currently available.")
        if available_ports:
            print("Available serial ports:")
            for port in available_ports:
                print(f"  {port.device}: {port.description}")
        else:
            print(
                "No serial ports were detected. Connect the ESP32 with a USB "
                "data cable and check Windows Device Manager."
            )
        return

    pressed: set[keyboard.Key] = set()
    state_lock = threading.Lock()
    stop_requested = threading.Event()
    reset_center_requested = threading.Event()

    center_degrees = 0.0
    opening_degrees = 0.0

    def on_press(key: keyboard.Key | keyboard.KeyCode) -> bool | None:
        if key == keyboard.Key.esc:
            stop_requested.set()
            return False
        if key == keyboard.Key.space:
            with state_lock:
                pressed.clear()
            return None
        if isinstance(key, keyboard.KeyCode) and key.char:
            if key.char.lower() == "r":
                reset_center_requested.set()
                return None
        if key in {
            keyboard.Key.left,
            keyboard.Key.right,
            keyboard.Key.up,
            keyboard.Key.down,
        }:
            with state_lock:
                pressed.add(key)
        return None

    def on_release(key: keyboard.Key | keyboard.KeyCode) -> None:
        with state_lock:
            pressed.discard(key)

    print("Keyboard controls:")
    print("  Left/Right : centerline -/+ at 10 deg/s")
    print("  Up/Down    : open/close total jaw angle at 10 deg/s")
    print("  Space      : stop changing targets")
    print("  R          : reset centerline to 0 degrees")
    print("  Esc        : stop and exit")

    try:
        link = serial.Serial(
            args.port,
            args.baud,
            timeout=0.0,
            write_timeout=0.5,
        )
    except SerialException as error:
        print(f"Could not open {args.port}: {error}")
        print("Close Arduino Serial Monitor and any other program using this port.")
        return

    with link:
        print(f"Opened {args.port} at {args.baud} baud; waiting for ESP32 startup...")
        time.sleep(args.boot_delay)
        link.reset_input_buffer()
        listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        listener.start()
        previous_time = time.monotonic()

        try:
            while not stop_requested.is_set():
                loop_started = time.monotonic()
                elapsed = loop_started - previous_time
                previous_time = loop_started

                with state_lock:
                    active_keys = set(pressed)

                center_direction = (
                    int(keyboard.Key.right in active_keys)
                    - int(keyboard.Key.left in active_keys)
                )
                opening_direction = (
                    int(keyboard.Key.up in active_keys)
                    - int(keyboard.Key.down in active_keys)
                )

                changed = False
                if reset_center_requested.is_set():
                    reset_center_requested.clear()
                    center_degrees = 0.0
                    changed = True

                if center_direction:
                    center_degrees += (
                        center_direction * RATE_DEGREES_PER_SECOND * elapsed
                    )
                    changed = True
                if opening_direction:
                    opening_degrees += (
                        opening_direction * RATE_DEGREES_PER_SECOND * elapsed
                    )
                    changed = True

                if changed:
                    center_degrees = clamp(
                        center_degrees,
                        MIN_CENTER_DEGREES,
                        MAX_CENTER_DEGREES,
                    )
                    opening_degrees = clamp(
                        opening_degrees,
                        MIN_OPENING_DEGREES,
                        MAX_OPENING_DEGREES,
                    )

                    # Preserve centerline and reduce opening at the envelope edge.
                    maximum_opening = 2.0 * (
                        MAX_CENTER_DEGREES - abs(center_degrees)
                    )
                    opening_degrees = min(opening_degrees, maximum_opening)

                    command = (
                        f"pose {math.radians(center_degrees):.6f} "
                        f"{math.radians(opening_degrees):.6f}\n"
                    )
                    link.write(command.encode("ascii"))
                    link.flush()
                    print(
                        f"\rcenter={center_degrees:+6.2f} deg  "
                        f"opening={opening_degrees:6.2f} deg",
                        end="",
                        flush=True,
                    )

                remaining = UPDATE_PERIOD_SECONDS - (time.monotonic() - loop_started)
                if remaining > 0.0:
                    time.sleep(remaining)
        finally:
            listener.stop()
            listener.join(timeout=1.0)
            print("\nKeyboard control stopped; servos hold their last target.")


if __name__ == "__main__":
    main()
