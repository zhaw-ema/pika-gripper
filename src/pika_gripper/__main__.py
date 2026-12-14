"""Command-line tool to inspect connected Pika Grippers."""

import sys

import tyro

from pika_gripper import Gripper, find_ports


def describe(gripper: Gripper) -> str:
    """Formats the current telemetry state of a gripper as one line."""
    state = gripper.state
    if state is None:
        return "no motor telemetry (24 V supply absent)"
    return (
        f"opening {state.opening_m * 1000:.1f} mm, "
        f"motor {'enabled' if state.enabled else 'disabled'}, "
        f"{state.voltage_v:.1f} V, driver {state.driver_temperature_c} C, "
        f"motor {state.motor_temperature_c} C"
    )


def inspect(ports: tyro.conf.Positional[tuple[str, ...]] = ()) -> None:
    """Prints the state of connected Pika Grippers without enabling motor torque.

    Args:
        ports: Serial device paths to inspect. Auto-detects all connected grippers when omitted.
    """
    targets = ports or find_ports()
    if not targets:
        sys.exit("no Pika Gripper found")
    for port in targets:
        with Gripper(port) as gripper:
            print(f"{port}: {describe(gripper)}")


def main() -> None:
    """Entry point for the pika-gripper CLI."""
    tyro.cli(inspect)


if __name__ == "__main__":
    main()
