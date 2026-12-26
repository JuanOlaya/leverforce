"""Haptic rendering profiles for LeverForce (MUM 2026).

Implements the five haptic sensation categories characterized in the paper:
  1. vibration_unpaved   - Fine vibration (+/-1.5 deg @ 22.28 Hz, unpaved road)
  2. vibration_bumpy     - Macro vibration (+/-2.7 deg @ 14.56 Hz, bumpy terrain)
  3. impact              - Rapid pitch stroke (-78 deg -> 0 deg in 0.332 s, cup & ball catch)
  4. motion              - Sustained lateral wind roll force (helicopter turbulence)
  5. resistance          - 1.20:1 handle-coupled roll resistance with 2D Kalman smoothing (car steering)
  6. weight_distribution - Smooth 2.634 s pitch shift (0 deg -> -78 deg, ball release / CoG shift)
  7. idle                - Neutral downward vertical position (0, 0)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leverforce_ros2.kinematics import (
    MAX_ANGLE_RAD,
    STEERING_COUPLING_RATIO,
    LeverAngles,
    clamp,
    clamp_angles,
)

VALID_PROFILES: tuple[str, ...] = (
    'idle',
    'vibration_unpaved',
    'vibration_bumpy',
    'impact',
    'motion',
    'resistance',
    'weight_distribution',
)


def smoothstep(t: float) -> float:
    """Cubic Hermite EaseInOut matching Servo_Script.cs."""
    t_clamped = clamp(t, 0.0, 1.0)
    return t_clamped * t_clamped * (3.0 - 2.0 * t_clamped)


class KalmanFilter2D:
    """Lightweight 2D scalar Kalman filter matching `KarlmanFilter` in Servo_Script.cs."""

    def __init__(
        self,
        process_noise: float = 0.1,
        measurement_noise: float = 0.1,
        estimated_error: float = 1.0,
        initial_pitch: float = 0.0,
        initial_roll: float = 0.0,
    ) -> None:
        self.q = process_noise
        self.r = measurement_noise
        self.p_pitch = estimated_error
        self.p_roll = estimated_error
        self.x_pitch = initial_pitch
        self.x_roll = initial_roll

    def reset(self, pitch: float = 0.0, roll: float = 0.0) -> None:
        self.x_pitch = pitch
        self.x_roll = roll
        self.p_pitch = 1.0
        self.p_roll = 1.0

    def update(self, pitch: float, roll: float) -> tuple[float, float]:
        self.p_pitch += self.q
        self.p_roll += self.q

        k_pitch = self.p_pitch / (self.p_pitch + self.r)
        k_roll = self.p_roll / (self.p_roll + self.r)

        self.x_pitch += k_pitch * (pitch - self.x_pitch)
        self.x_roll += k_roll * (roll - self.x_roll)

        self.p_pitch *= 1.0 - k_pitch
        self.p_roll *= 1.0 - k_roll
        return self.x_pitch, self.x_roll


@dataclass
class ControllerInput:
    """Minimal controller state extracted from /vr/controller_pose."""

    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    lateral_pos_m: float = 0.0


class HapticRenderer:
    """Stateful haptic rendering engine mapping VR input + profile to 2-DoF lever angles."""

    # Characterization constants from MUM 2026 Section 3.5
    UNPAVED_FREQ_HZ: float = 22.28
    UNPAVED_AMP_RAD: float = math.radians(1.5)

    BUMPY_FREQ_HZ: float = 14.56
    BUMPY_AMP_RAD: float = math.radians(2.7)

    IMPACT_DURATION_S: float = 0.332
    WEIGHT_DIST_DURATION_S: float = 2.634

    def __init__(self, initial_profile: str = 'resistance', intensity: float = 1.0) -> None:
        self._profile: str = 'idle'
        self._intensity: float = 1.0
        self._profile_start_time: float = 0.0
        self._kalman = KalmanFilter2D()
        self.set_profile(initial_profile, intensity=intensity, now_s=0.0)

    @property
    def profile(self) -> str:
        return self._profile

    @property
    def intensity(self) -> float:
        return self._intensity

    def set_profile(self, profile: str, intensity: float = 1.0, now_s: float = 0.0) -> tuple[bool, str]:
        """Switch active haptic rendering profile."""
        normalized = profile.strip().lower()
        if normalized not in VALID_PROFILES:
            return (
                False,
                f"Unknown profile '{profile}'. Valid profiles: {', '.join(VALID_PROFILES)}",
            )
        self._profile = normalized
        self._intensity = clamp(float(intensity), 0.0, 1.5)
        self._profile_start_time = now_s
        if normalized == 'resistance':
            self._kalman.reset()
        return True, f"Active haptic profile set to '{self._profile}' (intensity={self._intensity:.2f})"

    def compute_target(self, vr_input: ControllerInput, now_s: float) -> LeverAngles:
        """Compute target (pitch_rad, roll_rad) for the current profile and timestamp."""
        elapsed = max(0.0, now_s - self._profile_start_time)
        scale = self._intensity

        if self._profile == 'idle':
            return LeverAngles(0.0, 0.0)

        if self._profile == 'vibration_unpaved':
            osc = self.UNPAVED_AMP_RAD * scale * math.sin(2.0 * math.pi * self.UNPAVED_FREQ_HZ * elapsed)
            # Small superimposed vibration on roll around current steering coupling
            base_roll = clamp(vr_input.roll_rad * STEERING_COUPLING_RATIO, -MAX_ANGLE_RAD, MAX_ANGLE_RAD)
            return clamp_angles(osc, base_roll + osc)

        if self._profile == 'vibration_bumpy':
            osc = self.BUMPY_AMP_RAD * scale * math.sin(2.0 * math.pi * self.BUMPY_FREQ_HZ * elapsed)
            base_roll = clamp(vr_input.roll_rad * STEERING_COUPLING_RATIO, -MAX_ANGLE_RAD, MAX_ANGLE_RAD)
            return clamp_angles(osc, base_roll + osc)

        if self._profile == 'impact':
            # Cup & ball catch: rapid pitch stroke from -78 deg (forward) to 0 deg (vertical) in 332 ms.
            # Cycles smoothly in demo mode every 2.0 s so RViz viewers can observe repeated impacts.
            cycle_t = elapsed % 2.0
            if cycle_t < self.IMPACT_DURATION_S:
                progress = cycle_t / self.IMPACT_DURATION_S
                pitch = -MAX_ANGLE_RAD * scale * (1.0 - progress)
            elif cycle_t < 1.2:
                pitch = 0.0
            else:
                # Reset smoothly back to -78 deg ready for next catch
                reset_progress = smoothstep((cycle_t - 1.2) / 0.8)
                pitch = -MAX_ANGLE_RAD * scale * reset_progress
            return clamp_angles(pitch, 0.0)

        if self._profile == 'weight_distribution':
            # Ball release: smooth pitch return from 0 deg to -78 deg over 2.634 s (EaseInOut).
            progress = smoothstep(elapsed / self.WEIGHT_DIST_DURATION_S)
            pitch = -MAX_ANGLE_RAD * scale * progress
            return clamp_angles(pitch, 0.0)

        if self._profile == 'motion':
            # Helicopter sustained lateral wind force: combines gentle wind gust with lateral pose.
            wind_gust = 0.75 * MAX_ANGLE_RAD * math.sin(0.6 * elapsed) + 0.25 * MAX_ANGLE_RAD * math.sin(1.7 * elapsed)
            roll = (wind_gust + 0.5 * vr_input.lateral_pos_m) * scale
            return clamp_angles(0.0, roll)

        if self._profile == 'resistance':
            # Car steering: 1.20:1 coupling to handle roll (+/-65 deg -> +/-78 deg), Kalman smoothed.
            raw_roll = vr_input.roll_rad * STEERING_COUPLING_RATIO * scale
            raw_pitch = vr_input.pitch_rad * 0.25 * scale
            filtered_pitch, filtered_roll = self._kalman.update(raw_pitch, raw_roll)
            return clamp_angles(filtered_pitch, filtered_roll)

        return LeverAngles(0.0, 0.0)
