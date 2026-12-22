#include <Servo.h>

Servo ds3240;
#define M_PI 3.14159265358979323846

// Motion parameters
float freq = .5;    // Hz
float dt   = 0.01; // seconds (100 Hz update)
float amp  = 50.0; // degrees (± amplitude)

// Time tracking
unsigned long t0 = 0;
unsigned long t_c = 0;

// Servo calibration (180° servo, 500–2500us range)
// Mapping: angle = 0.09 * us - 45
// => us = (angle + 45) / 0.09
int center_angle = 90;  // midpoint of 0–180°
int center_us;

void setup() {
  delay(2000);

  // Attach servo with full range
  ds3240.attach(9, 500, 2500);

  // Compute center position in microseconds
  center_us = int((center_angle + 45) / 0.09);

  // Move to center
  ds3240.writeMicroseconds(center_us);
  delay(2000);

  t0 = millis();
  t_c = t0;
}

void loop() {
  unsigned long t_d = millis();
  float t = (t_d - t0) / 1000.0;
  float delta_t = (t_d - t_c) / 1000.0;

  if (delta_t >= dt) {
    // Sinusoidal motion (centered at 0°)
    float angle = amp * sin(2 * M_PI * freq * t);

    // Convert angle → microseconds
    int pos = center_us + int(angle / 0.09);

    // Safety clamp (important!)
    if (pos < 500)  pos = 500;
    if (pos > 2500) pos = 2500;

    ds3240.writeMicroseconds(pos);
    t_c = t_d;
  }
}
