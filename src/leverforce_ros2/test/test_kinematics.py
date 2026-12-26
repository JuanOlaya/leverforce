"""Unit tests for LeverForce kinematics, torque model, and Arduino serial encoding."""

import math

import pytest

from leverforce_ros2.kinematics import (
    MAX_ANGLE_RAD,
    angles_to_serial_command,
    axis_torque_nm,
    clamp_angles,
    normalized_to_rad,
    quaternion_to_euler_xyz,
    rad_to_normalized,
    static_gravitational_torque_nm,
)


def test_clamp_angles_respects_78_deg_limit() -> None:
    clamped = clamp_angles(math.radians(120.0), math.radians(-95.0))
    assert clamped.pitch_rad == pytest.approx(MAX_ANGLE_RAD)
    assert clamped.roll_rad == pytest.approx(-MAX_ANGLE_RAD)


def test_normalized_roundtrip() -> None:
    for norm in (-1.0, -0.5, 0.0, 0.35, 1.0):
        rad = normalized_to_rad(norm)
        assert rad_to_normalized(rad) == pytest.approx(norm, abs=1e-9)


def test_serial_command_encoding() -> None:
    assert angles_to_serial_command(0.0, 0.0) == '0:0\n'
    assert angles_to_serial_command(MAX_ANGLE_RAD, -MAX_ANGLE_RAD) == '128:-128\n'
    # Over-range inputs must clamp cleanly to [-128, 128]
    assert angles_to_serial_command(5.0, -5.0) == '128:-128\n'


def test_static_torque_matches_paper_characterization() -> None:
    # Paper reports 0 N*m at vertical neutral and 0.46 N*m at +/-78 deg
    assert static_gravitational_torque_nm(0.0, 0.0) == pytest.approx(0.0, abs=1e-9)
    assert static_gravitational_torque_nm(MAX_ANGLE_RAD, 0.0) == pytest.approx(0.464, abs=0.005)
    assert static_gravitational_torque_nm(0.0, -MAX_ANGLE_RAD) == pytest.approx(0.464, abs=0.005)
    assert axis_torque_nm(-MAX_ANGLE_RAD) == pytest.approx(-0.464, abs=0.005)


def test_quaternion_to_euler_identity_and_axes() -> None:
    r, p, y = quaternion_to_euler_xyz(0.0, 0.0, 0.0, 1.0)
    assert (r, p, y) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)

    # Pure roll of +30 deg around X
    half = math.radians(30.0) / 2.0
    r, p, y = quaternion_to_euler_xyz(math.sin(half), 0.0, 0.0, math.cos(half))
    assert r == pytest.approx(math.radians(30.0), abs=1e-6)
    assert p == pytest.approx(0.0, abs=1e-6)
    assert y == pytest.approx(0.0, abs=1e-6)
