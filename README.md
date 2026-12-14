# pika-gripper

[![PyPI](https://img.shields.io/pypi/v/pika-gripper)](https://pypi.org/project/pika-gripper/)
[![CI](https://github.com/zhaw-ema/pika-gripper/actions/workflows/ci.yml/badge.svg)](https://github.com/zhaw-ema/pika-gripper/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

Python driver for AgileX Pika Grippers over USB serial (Linux, Python 3.10+).

## Installation

```sh
pip install pika-gripper
```

```sh
uv add pika-gripper
```

### Serial permissions

Grant serial port access (`dialout` on Ubuntu/Debian, `uucp` on Arch Linux) and log in again:

```sh
sudo usermod -aG dialout "$USER"
```

On NVIDIA Jetson, stock kernels omit the `ch341` driver required by the gripper's USB-serial adapter (`1a86:7522`); build and load `ch341.ko` for the running kernel.

## Usage

```python
from pika_gripper import Gripper, find_ports

with Gripper(find_ports()[0]) as gripper:
    gripper.enable()
    gripper.move_to(0.040)
    state = gripper.state
    print(state.opening_m, gripper.target_m)
```

Exiting the `with` block disables the motor and releases the port.

### Telemetry subscription

`Gripper.subscribe()` invokes a callback on the reader thread for each telemetry frame (~167 Hz). Record both `gripper.target_m` and `state.opening_m` (tracking lag is ~0.1 s), and align timestamps with `state.monotonic`:

```python
samples = []

with Gripper(find_ports()[0]) as gripper:
    gripper.subscribe(
        lambda state: samples.append(
            (state.monotonic, state.opening_m, gripper.target_m)
        )
    )
    gripper.enable()
    gripper.move_to(0.040)
```

### CLI

Inspect connected grippers without enabling motor torque:

```sh
pika-gripper [PORT ...]
```

`find_ports()` resolves ports via `/dev/serial/by-path` so multiple grippers keep deterministic names per USB socket across reboots (the CH341 adapters have no unique serial number).

## API

Exported from `pika_gripper`:

| Symbol | Description |
|---|---|
| `find_ports()` | Connected gripper serial ports, resolved via `/dev/serial/by-path`. |
| `MAX_OPENING_M` | Maximum commandable opening (`0.090` m). |
| `Gripper(port)` | Serial driver context manager; disables motor on `close()`. |
| `Gripper.enable()`, `disable()` | Enable or disable motor torque (`enable()` requires >= 20 V). |
| `Gripper.move_to(opening_m)` | Command target opening in metres (`[0, 0.090]`, clamped, non-blocking). |
| `Gripper.state` | Latest `GripperState`, or `None` when unpowered or stale (> 0.5 s). |
| `Gripper.enabled` | Whether motor torque is enabled according to `state`. |
| `Gripper.target_m` | Last commanded opening in metres (`None` until first `move_to`). |
| `Gripper.telemetry_age_s` | Seconds since the last accepted telemetry frame. |
| `Gripper.subscribe(listener)` | Register a reader-thread callback receiving each `GripperState`. |
| `GripperState` | `opening_m`, `angle_rad`, `speed_rad_s`, `current_ma`, `voltage_v`, `driver_temperature_c`, `motor_temperature_c`, `status`, `enabled`, `faults`, `monotonic`, `timestamp`. |
| `Status` | `IntFlag` bitmask for the firmware status byte (`ENABLED`, `HOMED`, fault bits). |
| `GripperError` | Raised when a command fails or a precondition is not met. |

## Hardware & protocol

Measured on firmware 1.3.4 (`460800` baud, 8N1, USB ID `1a86:7522`):

| Property | Value |
|---|---|
| Opening range | `0` to `0.090` m |
| Full stroke | `0.4` to `0.5` s |
| Tracking lag | ~`0.1` s |
| Rest position error | `0.2` to `0.7` mm |
| Minimum executed step | ~`0.5` mm |
| Grasp current limit | `0.8` A regulated (up to `0.55` A free motion) |
| Telemetry rate | `167` Hz (firmware-fixed, 6 ms period) |
| Supply | `24` V |

- **Commands:** 7-byte frames (`<Bf` + `\r\n`): `10` disable, `11` enable, `22` target motor angle in radians. `pika_gripper.linkage` converts between motor angle and fingertip opening through the offset slider-crank geometry (`1.5404` rad = `0.090` m).
- **Command rate:** Each ~180-byte telemetry frame occupies the line for ~3.9 ms of every 6 ms. Incoming commands truncate frames in transit; commanding at 30–50 Hz avoids excessive frame loss.
- **Fault & frame handling:** Empty unpowered frames (`state` -> `None`), truncated frames, corrupted numeric bytes, and spurious angle spikes (~1 in 3,500 frames) are filtered automatically.

## Development

```sh
git clone https://github.com/zhaw-ema/pika-gripper.git
cd pika-gripper
uv sync
uv run pytest
uv run ruff check .
uv run ruff format --check .
```

## License

[MIT](LICENSE)
