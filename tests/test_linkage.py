"""Tests for slider-crank linkage angle and opening conversions."""

import pytest

from pika_gripper.linkage import angle_from_opening, opening_from_angle


@pytest.mark.parametrize(
    ("angle_rad", "opening_m"),
    # Reference pairs from the vendor's conversion.
    [(0.0, 0.0), (1.5063, 0.0881), (1.5404, 0.0900)],
)
def test_opening_matches_the_vendor_sdk(angle_rad: float, opening_m: float) -> None:
    assert opening_from_angle(angle_rad) == pytest.approx(opening_m, abs=0.00005)


@pytest.mark.parametrize("opening_m", [0.0, 0.0005, 0.030, 0.060, 0.090])
def test_angle_from_opening_inverts_opening_from_angle(opening_m: float) -> None:
    assert opening_from_angle(angle_from_opening(opening_m)) == pytest.approx(
        opening_m, abs=1e-9
    )


def test_opening_is_clamped_to_the_range_of_the_fingers() -> None:
    assert angle_from_opening(-0.005) == angle_from_opening(0.0)
    assert angle_from_opening(0.120) == angle_from_opening(0.090)
