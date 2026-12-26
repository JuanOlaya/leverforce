"""Unit tests for the LeverForce haptic rendering engine."""

import math

import pytest

from leverforce_ros2.haptic_profiles import (
    VALID_PROFILES,
    ControllerInput,
    HapticRenderer,
)
from leverforce_ros2.kinematics import MAX_ANGLE_RAD


def test_set_profile_validation() -> None:
    renderer = HapticRenderer('idle')
    for profile in VALID_PROFILES:
        ok, msg = renderer.set_profile(profile, intensity=1.0, now_s=0.0)
        assert ok is True
        assert renderer.profile == profile
        assert profile in msg

    ok, msg = renderer.set_profile('nonexistent_mode', intensity=1.0, now_s=0.0)
    assert ok is False
    assert 'Unknown profile' in msg


def test_idle_returns_neutral() -> None:
    renderer = HapticRenderer('idle')
    target = renderer.compute_target(ControllerInput(roll_rad=0.8, pitch_rad=-0.5), now_s=1.0)
    assert target.pitch_rad == pytest.approx(0.0)
    assert target.roll_rad == pytest.approx(0.0)


def test_vibration_profiles_bounded_by_paper_amplitudes() -> None:
    neutral_in = ControllerInput()

    unpaved = HapticRenderer('vibration_unpaved', intensity=1.0)
    bumpy = HapticRenderer('vibration_bumpy', intensity=1.0)

    unpaved_peaks = [
        abs(unpaved.compute_target(neutral_in, now_s=i * 0.002).pitch_rad)
        for i in range(200)
    ]
    bumpy_peaks = [
        abs(bumpy.compute_target(neutral_in, now_s=i * 0.002).pitch_rad)
        for i in range(200)
    ]

    assert max(unpaved_peaks) == pytest.approx(math.radians(1.5), abs=1e-2)
    assert max(bumpy_peaks) == pytest.approx(math.radians(2.7), abs=1e-2)
    assert max(bumpy_peaks) > max(unpaved_peaks)


def test_impact_stroke_completes_in_332ms() -> None:
    renderer = HapticRenderer('impact', intensity=1.0)
    start = renderer.compute_target(ControllerInput(), now_s=0.0)
    end = renderer.compute_target(ControllerInput(), now_s=0.332)

    assert start.pitch_rad == pytest.approx(-MAX_ANGLE_RAD, abs=1e-4)
    assert end.pitch_rad == pytest.approx(0.0, abs=1e-4)
    assert end.roll_rad == pytest.approx(0.0)


def test_weight_distribution_smooth_return() -> None:
    renderer = HapticRenderer('weight_distribution', intensity=1.0)
    t0 = renderer.compute_target(ControllerInput(), now_s=0.0)
    t_mid = renderer.compute_target(ControllerInput(), now_s=2.634 / 2.0)
    t_end = renderer.compute_target(ControllerInput(), now_s=2.634)

    assert t0.pitch_rad == pytest.approx(0.0, abs=1e-6)
    assert t_mid.pitch_rad == pytest.approx(-MAX_ANGLE_RAD / 2.0, abs=1e-3)
    assert t_end.pitch_rad == pytest.approx(-MAX_ANGLE_RAD, abs=1e-6)


def test_motion_wind_stays_within_workspace() -> None:
    renderer = HapticRenderer('motion', intensity=1.0)
    for i in range(100):
        target = renderer.compute_target(ControllerInput(lateral_pos_m=0.2), now_s=i * 0.1)
        assert abs(target.roll_rad) <= MAX_ANGLE_RAD + 1e-9
        assert target.pitch_rad == pytest.approx(0.0)


def test_resistance_steering_coupling_and_kalman_convergence() -> None:
    renderer = HapticRenderer('resistance', intensity=1.0)
    # Handle rotated +40 deg -> expected lever roll = +48 deg (1.20:1 coupling)
    vr_in = ControllerInput(roll_rad=math.radians(40.0))
    target = None
    for i in range(30):
        target = renderer.compute_target(vr_in, now_s=i * 0.02)

    assert target is not None
    assert target.roll_rad == pytest.approx(math.radians(48.0), abs=math.radians(1.0))
