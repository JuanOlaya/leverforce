/*
 * LeverForce Arduino Firmware (Reference)
 * Drives the 2-DoF Hitec HSB-9380TH servo gimbal over Serial @ 115200 baud.
 * Wire protocol: "<pitch_int>:<roll_int>\n" where each integer is in [-128, 128].
 */
#include <Servo.h>

Servo myservoZ;  // Pitch axis servo (pin 9)
Servo myservoY;  // Roll axis servo (pin 8)

void setup() {
  Serial.begin(115200);
  myservoZ.attach(9);
  myservoY.attach(8);
}

void loop() {
  while (Serial.available() > 0) {
    String str = Serial.readStringUntil('\n');
    int sep = str.indexOf(':');
    if (sep < 0) {
      continue;
    }

    float float1 = str.substring(0, sep).toFloat();
    float float2 = str.substring(sep + 1).toFloat();

    // Shift and scale [-128, 128] to Hitec HSB-9380TH operating range (+/-77.5 deg around 95 deg)
    int koordinateZ = (int)(((float1 / 256.0) * 155.0) + 95.0);
    int koordinateY = (int)(((float2 / 256.0) * 155.0) + 95.0);

    Serial.println(koordinateZ);
    Serial.println(koordinateY);

    myservoZ.write(koordinateZ);
    myservoY.write(koordinateY);
  }
}
