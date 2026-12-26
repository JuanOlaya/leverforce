# LeverForce — ROS 2 & Docker Haptic Control Stack

[![ROS 2 CI & Docker](https://github.com/JuanOlaya/leverforce/actions/workflows/ci.yml/badge.svg)](https://github.com/JuanOlaya/leverforce/actions/workflows/ci.yml)
[![GitBuilding Docs](https://img.shields.io/badge/Docs-GitBuilding%20%2B%20BOM-E6731F)](https://juanolaya.github.io/leverforce/)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Docker](https://img.shields.io/badge/Docker-Ready-2496ED?logo=docker)](Dockerfile)
[![Code License: MIT](https://img.shields.io/badge/Code%20License-MIT-green.svg)](LICENSE)
[![Paper: CC BY 4.0](https://img.shields.io/badge/Paper-CC%20BY%204.0-lightgrey.svg)](https://dl.acm.org/doi/full/10.1145/3861188.3861231)

ROS 2 (Jazzy) software stack, 3D URDF visualization, unit tests, and Docker setup for **LeverForce**: *Rendering Versatile Haptic Feedback for VR Controllers using Weight-Shifting* (ACM MUM '26).

LeverForce is a handheld 2-DoF spherical weight-shifting VR controller that renders five distinct haptic sensations—**vibration, impact, motion, resistance, and weight distribution**—from a single compact pivoting lever mechanism. This repository decouples the original Unity/Arduino prototype into modular **ROS 2 (`rclpy`)** nodes with a **zero-hardware simulation mode** and **RViz2 visualization** so anyone can inspect, test, and extend the system without physical hardware or a VR headset.

---

## Architecture

```mermaid
flowchart LR
    VR["vr_input_node\n(Synthetic VR or Bridge)"] -->|"/vr/controller_pose\n(PoseStamped)"| HR["haptic_renderer_node\n(Weight-Shifting Profiles)"]
    HR -->|"/leverforce/target_weight_pos\n(WeightTarget)"| ACT["actuator_driver_node\n(Mock Servo or Arduino Serial)"]
    ACT -->|"/leverforce/actuator_state\n(JointState)"| RSP["robot_state_publisher\n+ RViz2 (URDF)"]
    CLI["User / CLI / Script"] -.->|"/leverforce/set_haptic_profile\n(SetHapticProfile.srv)"| HR
    CLI -.->|"/leverforce/calibrate\n(std_srvs/Trigger)"| ACT
```

### Nodes
| Node | Role |
|---|---|
| `vr_input_node` | Publishes VR controller pose to `/vr/controller_pose` (`geometry_msgs/PoseStamped`). Runs a smooth synthetic steering/sway trajectory in `mock_mode:=true`. |
| `haptic_renderer_node` | Maps controller pose + active haptic profile into 2-DoF target angles, normalized commands, and static torque on `/leverforce/target_weight_pos`. |
| `actuator_driver_node` | Executes target angles either via simulated servo dynamics (`mock_mode:=true`) or over Arduino serial (`115200` baud, `<pitch>:<roll>\n`) and publishes `sensor_msgs/JointState` on `/leverforce/actuator_state`. |
| `haptic_gui_node` | PyQt5 dark-themed desktop control panel with one-click buttons for all 5 paper haptic sensations, intensity slider, calibrate button, and live pitch/roll/torque telemetry. |

### Topics & Services
- **Topics**
  - `/vr/controller_pose` (`geometry_msgs/msg/PoseStamped`)
  - `/leverforce/target_weight_pos` (`leverforce_interfaces/msg/WeightTarget`)
  - `/leverforce/actuator_state` (`sensor_msgs/msg/JointState`)
- **Services**
  - `/leverforce/set_haptic_profile` (`leverforce_interfaces/srv/SetHapticProfile`)
  - `/leverforce/calibrate` (`std_srvs/srv/Trigger`)

---

## Mechanical & Haptic Specifications (MUM '26)

| Parameter | Value |
|---|---|
| Lever length ($L$) | `0.20 m` (hanging beneath grip) |
| Tip mass ($m$) | `0.242 kg` (`0.903 kg` total prototype mass, `52 mm` CoG shift) |
| Two-grip frame | `0.30 m` grip span, `0.12 m` height |
| Actuation | 2× Hitec HSB-9380TH servos (pitch & roll), `±78°` (`±1.361 rad`) |
| Peak static torque ($\tau_{\max}$) | `0.46 N·m` at `±78°` |
| Peak dynamic impact torque | `3.78 N·m` (`18.9 N` at lever tip, `332 ms` stroke) |
| Arduino serial protocol | `115200` baud, `<pitch_int>:<roll_int>\n` (`[-128, 128]`) |

### Supported Haptic Profiles
- `idle` — Neutral downward vertical position `(0, 0)`
- `vibration_unpaved` — Fine road vibration (`±1.5°` @ `22.28 Hz`)
- `vibration_bumpy` — Macro terrain vibration (`±2.7°` @ `14.56 Hz`)
- `impact` — Cup & ball catch stroke (`-78° → 0°` in `332 ms`)
- `motion` — Sustained lateral wind force (helicopter turbulence)
- `resistance` — `1.20:1` steering-coupled roll resistance with 2D Kalman smoothing
- `weight_distribution` — Smooth `2.634 s` pitch shift (`0° → -78°`, EaseInOut)

---

## Quickstart

### Option 1: Docker (Recommended for Reproducibility)

Run the full headless simulation stack with one command:

```bash
docker compose up --build
```

Run with **RViz2 3D visualization** (Linux X11 or Windows 11 WSLg):

```bash
xhost +local:docker  # Linux X11 only
docker compose --profile gui up --build leverforce-rviz
```

### Option 2: Run in Browser (GitHub Codespaces — Zero Local Install)

1. Click **Code → Codespaces → Create codespace on main**.
2. Wait for the container to build (`ros:jazzy` + `desktop-lite` noVNC).
3. Open forwarded port **6080** in your browser (password: `vscode`), then run in the terminal:
   ```bash
   source /opt/ros/jazzy/setup.bash && source install/setup.bash
   ros2 launch leverforce_ros2 leverforce_sim.launch.py
   ```
   Both **RViz2** and the **PyQt5 Haptic Control Panel** will open directly inside the browser desktop.

### Option 3: Native ROS 2 Jazzy (Ubuntu 24.04 / WSL2)

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# Launch simulation + RViz2 + PyQt5 Haptic Control Panel
ros2 launch leverforce_ros2 leverforce_sim.launch.py

# Or headless (no RViz2, no GUI)
ros2 launch leverforce_ros2 leverforce_sim.launch.py use_rviz:=false use_gui:=false
```

---

## Interactive Control Examples

In a second sourced terminal (or via `docker exec -it leverforce_sim bash`):

```bash
# Switch haptic profile dynamically
ros2 service call /leverforce/set_haptic_profile leverforce_interfaces/srv/SetHapticProfile "{profile: 'impact', intensity: 1.0}"
ros2 service call /leverforce/set_haptic_profile leverforce_interfaces/srv/SetHapticProfile "{profile: 'vibration_bumpy', intensity: 1.0}"
ros2 service call /leverforce/set_haptic_profile leverforce_interfaces/srv/SetHapticProfile "{profile: 'motion', intensity: 1.0}"
ros2 service call /leverforce/set_haptic_profile leverforce_interfaces/srv/SetHapticProfile "{profile: 'weight_distribution', intensity: 1.0}"

# Home / calibrate the mechanism to vertical neutral
ros2 service call /leverforce/calibrate std_srvs/srv/Trigger "{}"

# Inspect live actuator joint states and torque estimates
ros2 topic echo /leverforce/actuator_state
ros2 topic echo /leverforce/target_weight_pos
```

---

## Real Hardware Bridge (Arduino)

Flash `firmware/leverforce_arduino/leverforce_arduino.ino` to the Arduino driving the two Hitec HSB-9380TH servos (pins 8 & 9), connect via USB, and launch:

```bash
ros2 launch leverforce_ros2 leverforce_hw.launch.py serial_port:=/dev/ttyACM0 baudrate:=115200
```

If the serial port is unavailable, `actuator_driver_node` logs an error and safely falls back to `mock_mode`.

---

## Running Unit Tests

```bash
# Pure Python unit tests (kinematics, torque model, serial encoding, haptic profiles)
PYTHONPATH=src/leverforce_ros2 pytest src/leverforce_ros2/test -v

# Or via colcon
colcon test --packages-select leverforce_ros2 --event-handlers console_direct+
```

---

## Citation

If you use LeverForce or this ROS 2 stack in your research, please cite:

```bibtex
@inproceedings{olayafigueroa2026leverforce,
  author    = {Olaya-Figueroa, Juan F. and Kalus, Alexander and Streicher, Ferdinand and Wolf, Katrin},
  title     = {LeverForce: Rendering Versatile Haptic Feedback for VR Controllers using Weight-Shifting},
  booktitle = {Proceedings of the 25th International Conference on Mobile and Ubiquitous Multimedia (MUM '26)},
  year      = {2026},
  month     = dec,
  location  = {Glasgow, United Kingdom},
  publisher = {ACM},
  doi       = {10.1145/3861188.3861231},
  isbn      = {979-8-4007-2791-7/2026/12}
}
```
