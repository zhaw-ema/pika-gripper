"""Serial wire protocol for AgileX Pika Grippers (firmware 1.3.4)."""

import re
import struct
import time
from dataclasses import dataclass
from enum import IntEnum, IntFlag

from pika_gripper.linkage import opening_from_angle

_FRAME_START = b'{\r\n"motor":'
_FRAME = re.compile(
    rb"""
    \{\r\n"motor":\{\r\n
    "Speed":(?P<speed>-?\d+(?:\.\d+)?),\r\n
    "Current":(?P<current>-?\d+),\r\n
    "Position":(?P<angle>-?\d+(?:\.\d+)?)\r\n
    \}\r\n,\r\n
    "motorstatus":\{\r\n
    "Voltage":(?P<voltage>\d+(?:\.\d+)?),\r\n
    "DriverTemp":(?P<driver_temperature>-?\d+),\r\n
    "MotorTemp":(?P<motor_temperature>-?\d+),\r\n
    "Status":"0x(?P<status>[0-9a-fA-F]+)",\r\n
    "BusCurrent":-?\d+\r\n
    \}\r\n\r\n\}
    |
    \{\r\n"motor":,\r\n"motorstatus":\r\n\}
    """,
    re.VERBOSE,
)


class Status(IntFlag):
    """Firmware telemetry status bitmask.

    ENABLED and HOMED report motor state; all other bits indicate faults.
    """

    LOW_VOLTAGE = 0x01
    MOTOR_OVER_TEMPERATURE = 0x02
    OVERCURRENT = 0x04
    DRIVER_OVER_TEMPERATURE = 0x08
    SENSOR_FAULT = 0x10
    DRIVER_ERROR = 0x20
    ENABLED = 0x40
    HOMED = 0x80


FAULTS = (
    Status.LOW_VOLTAGE
    | Status.MOTOR_OVER_TEMPERATURE
    | Status.OVERCURRENT
    | Status.DRIVER_OVER_TEMPERATURE
    | Status.SENSOR_FAULT
    | Status.DRIVER_ERROR
)


class Command(IntEnum):
    """Serial command identifiers."""

    DISABLE = 10
    ENABLE = 11
    POSITION = 22
    """Commands a target motor angle in radians."""


def encode(command: Command, value: float = 0.0) -> bytes:
    """Encodes a 7-byte command frame (little-endian uint8, float32, CRLF).

    Args:
        command: Command identifier.
        value: Command payload; used only by Command.POSITION.

    Returns:
        Encoded command bytes.
    """
    return struct.pack("<Bf", command, value) + b"\r\n"


@dataclass(frozen=True)
class GripperState:
    """Decoded telemetry frame.

    Attributes:
        timestamp: Reception wall-clock time in seconds (time.time()).
        monotonic: Reception monotonic time in seconds (time.monotonic()).
        opening_m: Measured fingertip opening in metres (0 when closed).
        angle_rad: Measured motor angle in radians (0 when closed).
        speed_rad_s: Motor angular velocity in rad/s.
        current_ma: Motor phase current in mA (retains last value while disabled).
        voltage_v: Motor driver supply voltage in V.
        driver_temperature_c: Motor driver temperature in degrees Celsius.
        motor_temperature_c: Motor temperature in degrees Celsius.
        status: Firmware status bitmask.
    """

    timestamp: float
    monotonic: float
    opening_m: float
    angle_rad: float
    speed_rad_s: float
    current_ma: int
    voltage_v: float
    driver_temperature_c: int
    motor_temperature_c: int
    status: Status

    @property
    def enabled(self) -> bool:
        """Whether the motor is enabled."""
        return Status.ENABLED in self.status

    @property
    def faults(self) -> Status:
        """Active fault flags (falsy when no fault bit is set)."""
        return self.status & FAULTS


class FrameReader:
    """Streaming decoder for Pika Gripper telemetry frames.

    Incoming host commands truncate any telemetry frame in transit; incomplete or
    corrupted frames are discarded and decoding resynchronizes on the next header.
    """

    def __init__(self) -> None:
        self._buffer = b""

    def feed(self, data: bytes) -> list[GripperState | None]:
        """Appends raw serial bytes and decodes all complete frames.

        Args:
            data: Raw bytes read from the serial port in arbitrary chunk sizes.

        Returns:
            Decoded frames in arrival order. None represents an empty frame emitted
            while the motor driver lacks 24 V supply.
        """
        self._buffer += data
        frames = []
        end = 0
        for match in _FRAME.finditer(self._buffer):
            frames.append(self._decode(match))
            end = match.end()
        self._buffer = self._unfinished_frame(self._buffer[end:])
        return frames

    @staticmethod
    def _decode(match: re.Match[bytes]) -> GripperState | None:
        if match["angle"] is None:
            return None
        angle_rad = float(match["angle"])
        return GripperState(
            timestamp=time.time(),
            monotonic=time.monotonic(),
            opening_m=opening_from_angle(angle_rad),
            angle_rad=angle_rad,
            speed_rad_s=float(match["speed"]),
            current_ma=int(match["current"]),
            voltage_v=float(match["voltage"]),
            driver_temperature_c=int(match["driver_temperature"]),
            motor_temperature_c=int(match["motor_temperature"]),
            status=Status(int(match["status"], 16)),
        )

    @staticmethod
    def _unfinished_frame(tail: bytes) -> bytes:
        start = tail.rfind(_FRAME_START)
        if start >= 0:
            return tail[start:]
        # Retain a trailing slice in case the frame start marker spans reads.
        return tail[-(len(_FRAME_START) - 1) :]
