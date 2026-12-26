# Target state for the LeverForce 2-DoF weight-shifting lever mechanism.
std_msgs/Header header

# Target lever angles relative to downward vertical neutral [rad], clamped to [-1.361, +1.361] (+/-78 deg).
float64 pitch_rad
float64 roll_rad

# Normalized actuator command in [-1.0, +1.0] (maps linearly to [-128, +128] serial protocol).
float64 pitch_norm
float64 roll_norm

# Estimated static gravitational torque about the grip [N*m].
float64 estimated_torque_nm

# Active haptic profile name (e.g., idle, vibration_unpaved, vibration_bumpy, impact, motion, resistance, weight_distribution).
string profile
