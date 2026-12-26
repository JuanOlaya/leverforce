# ROS 2, RViz2 & Docker Software Stack

To make LeverForce reproducible and immediately testable without physical hardware or a VR headset, the control pipeline is implemented as a modular **ROS 2 (Jazzy)** workspace with a **zero-hardware simulation mode**, **3D CAD URDF visualization in RViz2**, a **PyQt5 Haptic Control Panel**, and **Docker / GitHub Codespaces** support.

## 1. ROS 2 Node Graph

| Node | Subscribes | Publishes | Services |
|---|---|---|---|
| `vr_input_node` | — | `/vr/controller_pose` (`PoseStamped`) | — |
| `haptic_renderer_node` | `/vr/controller_pose` | `/leverforce/target_weight_pos` (`WeightTarget`) | `/leverforce/set_haptic_profile` (`SetHapticProfile`) |
| `actuator_driver_node` | `/leverforce/target_weight_pos` | `/leverforce/actuator_state` (`JointState`) | `/leverforce/calibrate` (`Trigger`) |
| `robot_state_publisher` | `/leverforce/actuator_state` | `/tf`, `/robot_description` | — |
| `haptic_gui_node` | `/leverforce/target_weight_pos`, `/leverforce/actuator_state` | — | Calls `/leverforce/set_haptic_profile` & `/leverforce/calibrate` |

## 2. Running in Browser (GitHub Codespaces)

1. Open [github.com/JuanOlaya/leverforce](https://github.com/JuanOlaya/leverforce) and click **Code → Codespaces → Create codespace on main**.
2. Open forwarded port **6080** (noVNC desktop, password `vscode`).
3. Launch the full simulation with RViz2 and the PyQt5 Haptic Control Panel:
   ```bash
   source /opt/ros/jazzy/setup.bash && source install/setup.bash
   ros2 launch leverforce_ros2 leverforce_sim.launch.py
   ```

## 3. Running Locally with Docker

```bash
# Headless simulation (works on Windows/WSL2, Linux, macOS)
docker compose up --build

# Interactive 3D RViz2 + PyQt5 Haptic Control Panel (Linux X11 or Windows 11 WSLg)
docker compose --profile gui up --build leverforce-rviz
```

## 4. Connecting to Real Arduino Hardware

```bash
ros2 launch leverforce_ros2 leverforce_hw.launch.py serial_port:=/dev/ttyACM0 baudrate:=115200
```

If the serial port is unavailable, `actuator_driver_node` logs a warning and safely falls back to simulated servo dynamics.

## 5. Automated Testing & CI

Unit tests in `src/leverforce_ros2/test/` verify angle clamping (`±78°`), static torque physics (`0.46 N·m`), Arduino serial encoding (`[-128, 128]`), and all five haptic rendering profiles:

```bash
PYTHONPATH=src/leverforce_ros2 pytest src/leverforce_ros2/test -v
```
