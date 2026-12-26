# LeverForce: Rendering Versatile Haptic Feedback for VR Controllers using Weight-Shifting

**LeverForce** is a handheld 2-DoF spherical weight-shifting VR controller published at **ACM MUM '26** (*25th International Conference on Mobile and Ubiquitous Multimedia*, Glasgow, UK).

A single compact pivoting lever (`L = 0.20 m`) carrying a tip mass (`m = 0.242 kg`) is actuated in pitch and roll (`±78°`) by two high-torque servos (**Hitec HSB-9380TH**) mounted beneath a two-grip frame (`0.30 m × 0.12 m`). By modulating mass trajectory, speed, and frequency, LeverForce renders **five distinct haptic sensation categories** from one mechanism:

1. **Vibration** — Unpaved road (`±1.5° @ 22.28 Hz`, `3.15 N`) and bumpy terrain (`±2.7° @ 14.56 Hz`, `6.18 N`)
2. **Impact** — Rapid pitch deceleration stroke (`-78° → 0°` in `332 ms`, `18.9 N`, `3.78 N·m` peak torque)
3. **Motion** — Sustained lateral wind force (`±78°`, up to `0.46 N·m`)
4. **Resistance** — Steering-coupled roll torque (`1.20:1` ratio, `±65°` handle → `±78°` lever, `0.46 N·m`)
5. **Weight Distribution** — Smooth center-of-gravity shift (`0° → -78°` in `2.634 s`, `52 mm` CoG shift)

---

## Documentation Guide

- **[Bill of Materials](index_BOM.html)** — Complete auto-generated list of electronics, 3D-printed parts, fasteners, and weights.
- **[3D Printing & Assembly](assembly.md){step}** — Mechanical build instructions and 3D-printed V3 geometry.
- **[Electronics & Firmware](electronics.md){step}** — Wiring, power regulation (LM2596), Arduino pinout, and `115200` baud serial protocol.
- **[ROS 2, RViz2 & Docker](ros2-docker.md)** — Modular `rclpy` architecture, URDF visualization, PyQt5 Haptic Control Panel, Docker, and GitHub Codespaces.
- **[Technical Characterization](characterization.md)** — Measured force, torque, frequency, and latency metrics from the MUM '26 paper.

---

## Publication & License

- **Full Paper (Open Access, CC BY 4.0):** [Download MUM '26 PDF](../paper/3861188.3861231.pdf) · [ACM Digital Library](https://dl.acm.org/doi/full/10.1145/3861188.3861231)
- **Source Repository:** [github.com/JuanOlaya/leverforce](https://github.com/JuanOlaya/leverforce) (Code: MIT · Paper & Docs: CC BY 4.0)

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
