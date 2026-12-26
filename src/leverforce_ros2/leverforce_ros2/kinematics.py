"""Physical parameters, kinematics, torque model, and Arduino serial protocol for LeverForce.

Mechanical specifications from Olaya-Figueroa et al. (MUM 2026):
  - Lever length: L = 0.20 m
  - Tip mass: m = 0.242 kg (total prototype mass 0.903 kg)
  - Two-grip frame: 0.30 m wide between grip centers, 0.12 m tall
  - Dual-axis servo actuation (Hitec HSB-9380TH): +/-78 deg (+/-1.361357 rad) pitch & roll
  - Serial wire protocol: "<pitch_int>:<roll_int>\\n" at 115200 baud, integers in [-128, 128]
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Physical constants from LeverForce (MUM 2026)
LEVER_LENGTH_M: float = 0.20
TIP_MASS_KG: float = 0.242
TOTAL_MASS_KG: float = 0.903
GRIP_SPAN_M: float = 0.30
FRAME_HEIGHT_M: float = 0.12
GRAVITY_M_S2: float = 9.81

MAX_ANGLE_DEG: float = 78.0
MAX_ANGLE_RAD: float = math.radians(MAX_ANGLE_DEG)  # ~1.361357 rad
STEERING_HANDLE_MAX_DEG: float = 65.0
STEERING_COUPLING_RATIO: float = 1.20  # 65 deg handle -> 78 deg lever

SERIAL_LIMIT: int = 128
SERIAL_BAUDRATE: int = 115200


@dataclass(frozen=True)
class LeverAngles:
    """Clamped 2-DoF lever angles in radians relative to downward vertical neutral."""

    pitch_rad: float
    roll_rad: float


def clamp(value: float, low: float, high: float) -> float:
    """Clamp a scalar to [low, high]."""
    return max(low, min(high, value))


def clamp_angles(pitch_rad: float, roll_rad: float) -> LeverAngles:
    """Clamp pitch and roll angles to the physical +/-78 deg workspace."""
    return LeverAngles(
        pitch_rad=clamp(pitch_rad, -MAX_ANGLE_RAD, MAX_ANGLE_RAD),
        roll_rad=clamp(roll_rad, -MAX_ANGLE_RAD, MAX_ANGLE_RAD),
    )


def rad_to_normalized(angle_rad: float) -> float:
    """Map an angle in [-MAX_ANGLE_RAD, +MAX_ANGLE_RAD] to [-1.0, +1.0]."""
    return clamp(angle_rad / MAX_ANGLE_RAD, -1.0, 1.0)


def normalized_to_rad(norm: float) -> float:
    """Map a normalized command in [-1.0, +1.0] to [-MAX_ANGLE_RAD, +MAX_ANGLE_RAD]."""
    return clamp(norm, -1.0, 1.0) * MAX_ANGLE_RAD


def angles_to_serial_command(pitch_rad: float, roll_rad: float) -> str:
    """Encode pitch and roll angles into the LeverForce Arduino serial protocol.

    Matches `servo_test_koordinate.ino` and `Servo_Script.cs`:
        "<pitch_int>:<roll_int>\\n" with integers in [-128, 128].
    """
    clamped = clamp_angles(pitch_rad, roll_rad)
    pitch_int = int(round(rad_to_normalized(clamped.pitch_rad) * SERIAL_LIMIT))
    roll_int = int(round(rad_to_normalized(clamped.roll_rad) * SERIAL_LIMIT))
    pitch_int = int(clamp(pitch_int, -SERIAL_LIMIT, SERIAL_LIMIT))
    roll_int = int(clamp(roll_int, -SERIAL_LIMIT, SERIAL_LIMIT))
    return f'{pitch_int}:{roll_int}\n'


def static_gravitational_torque_nm(pitch_rad: float, roll_rad: float) -> float:
    """Compute static gravitational torque magnitude about the grip pivot [N*m].

    In the paper, tau = m * g * L * cos(alpha_horizontal) = m * g * L * sin(theta_vertical).
    For combined 2-DoF tilt (pitch, roll), the lever tip unit vector in the grip frame
    has vertical component cos(pitch) * cos(roll), so sin(total_tilt) = sqrt(1 - (cos(p)*cos(r))^2).
    At 78 deg single-axis tilt: 0.242 * 9.81 * 0.20 * sin(78 deg) = 0.464 N*m.
    """
    clamped = clamp_angles(pitch_rad, roll_rad)
    cos_total = clamp(math.cos(clamped.pitch_rad) * math.cos(clamped.roll_rad), -1.0, 1.0)
    sin_total = math.sqrt(max(0.0, 1.0 - cos_total * cos_total))
    return TIP_MASS_KG * GRAVITY_M_S2 * LEVER_LENGTH_M * sin_total


def axis_torque_nm(angle_rad: float) -> float:
    """Compute signed static gravitational torque about a single axis [N*m]."""
    clamped = clamp(angle_rad, -MAX_ANGLE_RAD, MAX_ANGLE_RAD)
    return TIP_MASS_KG * GRAVITY_M_S2 * LEVER_LENGTH_M * math.sin(clamped)


def quaternion_to_euler_xyz(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """Convert a quaternion (x, y, z, w) to intrinsic XYZ (roll, pitch, yaw) in radians."""
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw
