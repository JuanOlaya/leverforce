# Technical Characterization (MUM '26)

All physical and haptic performance metrics below are reproduced from Section 3.5 of *LeverForce: Rendering Versatile Haptic Feedback for VR Controllers using Weight-Shifting* (Olaya-Figueroa et al., ACM MUM '26).

## Mechanism Parameters

| Parameter | Value |
|---|---|
| Lever length (`L`) | `0.20 m` |
| Tip mass (`m`) | `0.242 kg` (`27%` of prototype mass) |
| Total handheld mass | `0.903 kg` |
| Center-of-gravity displacement | `52 mm` |
| Two-grip frame dimensions | `0.30 m` grip span × `0.12 m` height |
| Operating angular range | `±78°` (`±1.361 rad`) in pitch and roll |
| Peak static gravitational torque (`τ = m g L sin θ`) | `0.46 N·m` at `±78°` |
| Natural free-pendulum frequency | `1.1 Hz` |

## Haptic Sensation Performance

| Sensation Category | ROS 2 Profile | VR Scenario | Motion / Parameters | Measured Output |
|---|---|---|---|---|
| **Vibration (Fine)** | `vibration_unpaved` | Car — unpaved road | `±1.5°` oscillation | `22.28 Hz` (SD `1.24`), `3.15 N` (SD `0.97`), `0.63 N·m` |
| **Vibration (Macro)** | `vibration_bumpy` | Car — bumpy terrain | `±2.7°` oscillation | `14.56 Hz` (SD `0.34`), `6.18 N` (SD `2.25`), `1.24 N·m` |
| **Impact** | `impact` | Cup & ball — catch | Pitch `192° → 270°` (`-78° → 0°`) in `332 ms` | `18.9 N` peak (SD `1.2`), `3.78 N·m` peak (SD `0.24`) |
| **Weight Distribution** | `weight_distribution` | Cup & ball — release | Pitch `270° → 192°` (`0° → -78°`) in `2634 ms` | `0 → 0.46 N·m` static torque, `52 mm` CoG shift |
| **Motion** | `motion` | Helicopter — lateral wind | Roll `±78°` around vertical (`270°`) | `0 → 0.46 N·m` sustained lateral torque (`2.4 N` tip load) |
| **Resistance** | `resistance` | Car — steering | `1.20:1` coupling (`±65°` handle → `±78°` lever) | `0 → 0.46 N·m` (`0.41 N·m/rad` at handle, `~1.5 N`/hand) |

## Measurement Setup

- **Impact & vibration forces:** PCE-PFG 100 force gauge in compression mode positioned horizontally against the lever tip (`n = 30` trials per condition).
- **Vibration frequency:** 3-axis ADXL345 accelerometer mounted on the grip, sampled at `400 Hz` with gravity offset removed.
- **Weight distribution, motion, and resistance:** Static equilibrium analysis at range extremes.
