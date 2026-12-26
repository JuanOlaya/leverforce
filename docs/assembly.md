# 3D Printing & Mechanical Assembly

LeverForce uses a two-grip handheld frame (`0.30 m` grip span, `0.12 m` height) supporting a 2-DoF spherical servo gimbal beneath the center grip. Total assembled prototype mass is **0.903 kg**, with a **0.242 kg** tip mass (`27%` of total mass) at the end of a **0.20 m** lever arm.

## 1. 3D Printed Parts (V3)

Print all structural parts in rigid PLA or PETG (recommended: `0.2 mm` layer height, `≥3` perimeters, `25–40%` gyroid infill for the gimbal bracket and lever arm):

* [Handle Grips (3× ergonomic grips)](../meshes/leverforce_base.stl){Qty: 3, Cat: PrintedPart}
* [Top Crossbar (Traverse oben)](../meshes/leverforce_base.stl){Qty: 1, Cat: PrintedPart}
* [Bottom Crossbar (Traverse unten)](../meshes/leverforce_base.stl){Qty: 1, Cat: PrintedPart}
* [HTC Vive Tracker Universal Mount](../meshes/leverforce_base.stl){Qty: 1, Cat: PrintedPart}
* [Grip-to-Servo Connector (Verbinder Griff Servo)](../meshes/leverforce_base.stl){Qty: 1, Cat: PrintedPart}
* [Inner Servo Gimbal Bracket (Halter Servo)](../meshes/leverforce_gimbal.stl){Qty: 1, Cat: PrintedPart}
* [Pivoting Lever Arm (Hebelarm, 0.20 m)](../meshes/leverforce_lever.stl){Qty: 1, Cat: PrintedPart}
* [Tip Mass Clamp (Klemmschelle)](../meshes/leverforce_lever.stl){Qty: 1, Cat: PrintedPart}

> **Tip:** Optimized STL sub-assemblies used by the ROS 2 URDF model are available in `src/leverforce_ros2/meshes/`.

## 2. Mechanical Hardware & Tip Mass

* [Tip Mass (0.242 kg steel/brass weight)]{Qty: 1, Cat: Material}
* [M3 Socket Head Screws & Nuts Assortment]{Qty: 1, Cat: Fastener}
* [Servo Horns & Mounting Screws (included with HSB-9380TH)]{Qty: 2, Cat: Fastener}
* [1/4"-20 Camera Screw (for HTC Vive Tracker mount)]{Qty: 1, Cat: Fastener}

## 3. Step-by-Step Assembly

1. **Assemble the two-grip frame:** Secure the three ergonomic grips between the top crossbar (`Traverse oben`) and bottom crossbar (`Traverse unten`) using M3 fasteners, maintaining `0.30 m` between the left and right grip centers.
2. **Mount the VR tracker bracket:** Attach the `HTC Vive Tracker Universal Mount` to the top crossbar and secure the [HTC Vive Tracker]{Qty: 1, Cat: Electronics} with the 1/4"-20 screw.
3. **Install the outer pitch servo:** Mount the `Verbinder Griff Servo` beneath the bottom crossbar and bolt the first [Hitec HSB-9380TH Servo]{Qty: 2, Cat: Electronics} with its output shaft aligned along the horizontal handlebar axis (pitch axis, `Y` in ROS).
4. **Assemble the 2-DoF gimbal:** Attach `Halter Servo` to the pitch servo horn, then mount the second Hitec HSB-9380TH servo orthogonally inside `Halter Servo` (roll axis, `X` in ROS).
5. **Attach lever arm and tip mass:** Mount `Hebelarm` (`L = 0.20 m`) to the roll servo horn so it hangs straight downward when both servos are centered (`0°`, `0°`). Clamp the `0.242 kg` tip mass at the end of the lever using `Klemmschelle`.
6. **Verify clearance:** Manually check smooth, unobstructed motion across `±78°` in both pitch and roll before powering the servos.
