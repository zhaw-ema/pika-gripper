"""Tests for Gripper port lifecycle and cleanup."""

import _thread
import os
import threading
from collections.abc import Iterator

import pytest
import serial

from pika_gripper import Gripper


@pytest.fixture
def silent_port() -> Iterator[str]:
    """A pseudo-terminal on which no telemetry arrives."""
    master, slave = os.openpty()
    yield os.ttyname(slave)
    os.close(master)
    os.close(slave)


def test_ctrl_c_while_waiting_for_telemetry_releases_the_port(
    silent_port: str,
) -> None:
    threading.Timer(0.1, _thread.interrupt_main).start()
    with pytest.raises(KeyboardInterrupt):
        Gripper(silent_port)

    serial.Serial(silent_port, exclusive=True).close()


def test_a_reader_thread_that_does_not_start_releases_the_port(
    silent_port: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    def refuse(thread: threading.Thread) -> None:
        raise RuntimeError("can't start new thread")

    monkeypatch.setattr(threading.Thread, "start", refuse)
    with pytest.raises(RuntimeError, match="can't start"):
        Gripper(silent_port)

    serial.Serial(silent_port, exclusive=True).close()
