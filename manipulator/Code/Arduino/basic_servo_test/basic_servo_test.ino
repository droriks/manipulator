#include <Servo.h>

Servo rollServo;
const int servoPin = 9;

// --- Sine wave parameters ---
float center = 70.0;      // center angle, degrees
float amplitude = 25.0;   // swing +/- from center, degrees (stay within 0-180 range)
float frequency = 1.0;    // Hz (cycles per second) — start slow

unsigned long startTime;

void setup() {
  Serial.begin(9600);
  rollServo.attach(servoPin);
  startTime = millis();
  Serial.println("Running sine sweep. Watch for stutter, hesitation, or overshoot.");
}

void loop() {
  float t = (millis() - startTime) / 1000.0;  // elapsed time in seconds
  float angle = center + amplitude * sin(2 * PI * frequency * t);

  rollServo.write((int)angle);

  Serial.print("t=");
  Serial.print(t, 2);
  Serial.print("  angle=");
  Serial.println(angle, 1);

  delay(20);  // ~50 updates/sec, smooth enough to see behavior
}
