# Electronics & Arduino Firmware

LeverForce uses an Arduino microcontroller to drive the two high-torque **Hitec HSB-9380TH** servos over PWM, powered via a dedicated step-down regulator to isolate servo peak currents from USB logic power.

## 1. Electronic Components

* [Arduino Uno / Nano Microcontroller]{Qty: 1, Cat: Electronics}
* [LM2596 DC-DC Buck Converter (3 A step-down)]{Qty: 1, Cat: Electronics}
* [External DC Power Supply (7.4 V, ≥5 A for HSB-9380TH servos)]{Qty: 1, Cat: Electronics}
* [USB Data Cable (PC to Arduino)]{Qty: 1, Cat: Electronics}
* [Jumper Wires & High-Current Servo Power Harness]{Qty: 1, Cat: Material}

## 2. Wiring & Pinout

| Signal | Arduino Pin | Target |
|---|---|---|
| Pitch Servo PWM (`myservoZ`) | **D9** | Outer Hitec HSB-9380TH (pitch axis) |
| Roll Servo PWM (`myservoY`) | **D8** | Inner Hitec HSB-9380TH (roll axis) |
| Common Ground (`GND`) | **GND** | Shared between Arduino, LM2596, and both servos |
| Servo Power (`V+`) | *External* | `7.4 V` regulated supply (do **not** power servos from Arduino 5 V pin) |

## 3. Flashing the Firmware

1. Open [leverforce_arduino.ino](../firmware/leverforce_arduino/leverforce_arduino.ino) in the Arduino IDE.
2. Select your board and COM/serial port (`/dev/ttyACM0` on Linux, `COM5` on Windows).
3. Upload the sketch.

## 4. Serial Wire Protocol (`115200` baud)

The host (ROS 2 `actuator_driver_node` or Unity) streams newline-terminated ASCII pairs:

```text
<pitch_int>:<roll_int>\n
```

- Each coordinate is an integer clamped to **`[-128, 128]`**, where `0:0\n` is the downward vertical neutral position.
- The firmware maps each value to the Hitec HSB-9380TH operating range (`±77.5°` around `95°`):
  ```cpp
  int koordinateZ = (int)(((float1 / 256.0) * 155.0) + 95.0);
  int koordinateY = (int)(((float2 / 256.0) * 155.0) + 95.0);
  ```
- Both the ROS 2 driver (`src/leverforce_ros2/leverforce_ros2/actuator_driver_node.py`) and the original Unity prototype share this exact wire protocol.
