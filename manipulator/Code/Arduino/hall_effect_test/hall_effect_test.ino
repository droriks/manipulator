//very basic trial code-

const int hallPin = 4;

void setup() {
  Serial.begin(9600);
  pinMode(hallPin, INPUT_PULLUP);
}

void loop() {
  int val = digitalRead(hallPin);
  Serial.println(val);
  delay(200);
}
