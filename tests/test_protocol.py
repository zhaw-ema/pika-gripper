"""Tests for serial telemetry frame decoding."""

from pika_gripper.protocol import FrameReader

# Frames as sent by firmware 1.3.4.
FRAME = (
    b'{\r\n"motor":{\r\n"Speed":0.000,\r\n"Current":0,\r\n"Position":1.5063\r\n}\r\n,\r\n'
    b'"motorstatus":{\r\n"Voltage":23.6,\r\n"DriverTemp":30,\r\n"MotorTemp":27,\r\n'
    b'"Status":"0x40",\r\n"BusCurrent":0\r\n}\r\n\r\n}\r\n'
)
FRAME_CUT_BY_A_COMMAND = (
    b'{\r\n"motor":{\r\n"Speed":0.000,\r\n"Current":-47,\r\n"Position":0.0026\r\n}\r\n,\r\n'
    b'"motorstatus":{\r\n"Vo'
)
FRAME_WITHOUT_24_V = b'{\r\n"motor":,\r\n"motorstatus":\r\n}\r\n'
# A byte doubled on the serial link, observed on hardware.
CORRUPTED_FRAME = FRAME.replace(b'"Position":1.5063', b'"Position":0..095')


def test_a_frame_cut_by_a_command_costs_only_itself() -> None:
    frames = FrameReader().feed(FRAME + FRAME_CUT_BY_A_COMMAND + FRAME)

    assert len(frames) == 2


def test_a_corrupted_frame_costs_only_itself() -> None:
    frames = FrameReader().feed(FRAME + CORRUPTED_FRAME + FRAME)

    assert len(frames) == 2


def test_a_frame_split_across_reads_is_decoded() -> None:
    reader = FrameReader()
    stream = FRAME * 3

    frames = [
        frame
        for start in range(0, len(stream), 7)
        for frame in reader.feed(stream[start : start + 7])
    ]

    assert len(frames) == 3


def test_a_frame_without_24_v_is_reported_as_none() -> None:
    assert FrameReader().feed(FRAME_WITHOUT_24_V) == [None]
