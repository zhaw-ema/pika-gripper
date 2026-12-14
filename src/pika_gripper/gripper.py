"""Serial driver for an AgileX Pika Gripper."""

import contextlib
import threading
import time
from collections.abc import Callable
from pathlib import Path
from types import TracebackType

import serial
from serial.tools import list_ports

from pika_gripper.linkage import angle_from_opening, opening_from_angle
from pika_gripper.protocol import Command, FrameReader, GripperState, encode

BAUD_RATE = 460_800
# USB vendor and product ID of the CH341 serial adapter.
USB_ID = (0x1A86, 0x7522)
# Maximum telemetry age before state is treated as stale.
STALE_AFTER_S = 0.5
# Minimum 24 V motor-driver supply voltage required to enable torque.
MIN_SUPPLY_V = 20.0
# Kinematic filter bounds for rejecting corrupted angle spikes (max speed ~12.5 rad/s).
MAX_SPEED_RAD_S = 30.0
JUMP_MARGIN_RAD = 0.1
# Timeouts for initial telemetry and motor enable/disable transitions.
FIRST_FRAME_TIMEOUT_S = 2.0
SWITCH_TIMEOUT_S = 1.0


class GripperError(RuntimeError):
    """Raised when a gripper command fails or a precondition is not met."""


def find_ports() -> list[str]:
    """Detects serial ports of connected Pika Grippers.

    Returns:
        Sorted port paths. Resolves to /dev/serial/by-path when available so each
        physical USB port keeps a deterministic path across reboots.
    """
    devices = sorted(
        port.device for port in list_ports.comports() if (port.vid, port.pid) == USB_ID
    )
    links = sorted(Path("/dev/serial/by-path").glob("*"), reverse=True)
    by_path = {str(link.resolve()): str(link) for link in links}
    return [by_path.get(device, device) for device in devices]


class Gripper:
    """Interface to a single Pika Gripper over USB serial.

    Starts a daemon thread that decodes 167 Hz telemetry frames on initialization.
    Exiting the context manager or calling close() disables the motor and releases
    the serial port.

    Attributes:
        port: Serial device path.
    """

    def __init__(self, port: str) -> None:
        """Opens the serial port exclusively and waits for the first telemetry frame.

        Args:
            port: Serial device path (e.g., from find_ports()).

        Raises:
            GripperError: No telemetry frame arrived within FIRST_FRAME_TIMEOUT_S.
            serial.SerialException: Port could not be opened or is held by another process.
        """
        self.port = port
        # A signal handler can invoke close() while this thread is writing.
        self._write_lock = threading.RLock()
        self._state: GripperState | None = None
        self._target_m: float | None = None
        self._listeners: list[Callable[[GripperState], None]] = []
        self._accepted_at = 0.0  # time.monotonic() of the last accepted frame.
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._read_frames, daemon=True)
        with contextlib.ExitStack() as cleanup:
            self._serial = cleanup.enter_context(
                serial.Serial(
                    port,
                    BAUD_RATE,
                    timeout=0.1,
                    write_timeout=SWITCH_TIMEOUT_S,
                    exclusive=True,
                )
            )
            self._thread.start()
            cleanup.callback(self.close)
            self._wait(
                lambda: self._accepted_at > 0,
                FIRST_FRAME_TIMEOUT_S,
                "no telemetry frame",
            )
            cleanup.pop_all()

    def __enter__(self) -> "Gripper":
        return self

    def __exit__(
        self,
        exception_type: type[BaseException] | None,
        exception: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()

    @property
    def state(self) -> GripperState | None:
        """Latest telemetry frame, or None when unpowered or older than STALE_AFTER_S."""
        if self.telemetry_age_s > STALE_AFTER_S:
            return None
        return self._state

    @property
    def telemetry_age_s(self) -> float:
        """Elapsed seconds since the last accepted telemetry frame."""
        return time.monotonic() - self._accepted_at

    @property
    def enabled(self) -> bool:
        """Whether the motor is enabled according to the latest state."""
        state = self.state
        return state is not None and state.enabled

    @property
    def target_m(self) -> float | None:
        """Last commanded opening in metres, or None from enable() until first move_to()."""
        return self._target_m

    def subscribe(self, listener: Callable[[GripperState], None]) -> None:
        """Registers a callback invoked on each accepted telemetry frame (~167 Hz).

        Args:
            listener: Callback executed on the reader thread. Must return quickly and
                must not raise.
        """
        self._listeners.append(listener)

    def enable(self) -> None:
        """Enables motor torque, holding the current position until the first move_to().

        Raises:
            GripperError: Supply voltage is below MIN_SUPPLY_V or the motor did not
                report enabled within SWITCH_TIMEOUT_S.
        """
        state = self.state
        if state is None or state.voltage_v < MIN_SUPPLY_V:
            found = "no motor telemetry" if state is None else f"{state.voltage_v} V"
            raise GripperError(
                f"{self.port}: the motor driver needs 24 V, found {found}"
            )
        self._target_m = None
        self._send(Command.ENABLE)
        self._wait(
            lambda: self.enabled, SWITCH_TIMEOUT_S, "the motor did not switch on"
        )

    def disable(self) -> None:
        """Disables motor torque, leaving the fingers unpowered in place.

        Raises:
            GripperError: The motor did not report disabled within SWITCH_TIMEOUT_S.
        """
        self._send(Command.DISABLE)
        self._wait(
            lambda: not self.enabled, SWITCH_TIMEOUT_S, "the motor did not switch off"
        )

    def move_to(self, opening_m: float) -> None:
        """Commands a target fingertip opening in metres (non-blocking).

        Fingers track moving targets with ~0.1 s lag and limit grasp current to 0.8 A
        on contact.

        Args:
            opening_m: Target opening in metres; clamped to [0, MAX_OPENING_M].

        Raises:
            GripperError: The motor is not enabled.
        """
        if not self.enabled:
            raise GripperError(f"{self.port}: the motor is not enabled")
        angle_rad = angle_from_opening(opening_m)
        self._send(Command.POSITION, angle_rad)
        self._target_m = opening_from_angle(angle_rad)

    def close(self) -> None:
        """Disables the motor, stops the reader thread, and closes the serial port."""
        if not self._serial.is_open:
            return
        with contextlib.ExitStack() as stack:
            stack.callback(self._serial.close)
            stack.callback(self._thread.join, timeout=SWITCH_TIMEOUT_S)
            stack.callback(self._closing.set)
            self.disable()

    def _send(self, command: Command, value: float = 0.0) -> None:
        with self._write_lock:
            self._serial.write(encode(command, value))

    def _wait(
        self, condition: Callable[[], bool], timeout: float, failure: str
    ) -> None:
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise GripperError(f"{self.port}: {failure} within {timeout} s")
            time.sleep(0.005)

    def _read_frames(self) -> None:
        reader = FrameReader()
        while not self._closing.is_set():
            try:
                data = self._serial.read(max(1, self._serial.in_waiting))
            except OSError:  # Serial device disconnected.
                return
            for frame in reader.feed(data):
                self._accept(frame)

    def _accept(self, frame: GripperState | None) -> None:
        now = time.monotonic()
        if self._is_jump(frame, now - self._accepted_at):
            return
        self._state, self._accepted_at = frame, now
        if frame is not None:
            for listener in self._listeners:
                listener(frame)

    def _is_jump(self, frame: GripperState | None, elapsed: float) -> bool:
        """Returns whether the reported angle exceeds the travel bound since the prior frame.

        Firmware 1.3.4 emits spurious 0.0 or 2.0 rad spikes roughly once per 3,500 frames.

        Args:
            frame: Newly decoded frame.
            elapsed: Seconds since the last accepted frame.
        """
        previous = self._state
        if frame is None or previous is None:
            return False
        reach = JUMP_MARGIN_RAD + MAX_SPEED_RAD_S * elapsed
        return abs(frame.angle_rad - previous.angle_rad) > reach
