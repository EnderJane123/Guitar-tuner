// Connect ZK-5AD Motor 1 control pins to safe ESP32 GPIO pins
const int motorPin1 = 18;  // ZK-5AD D0
const int motorPin2 = 19;  // ZK-5AD D1

void setup() {
  Serial.begin(115200);
  pinMode(motorPin1, OUTPUT);
  pinMode(motorPin2, OUTPUT);

  // Ensure motor starts stopped
  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
}

void loop() {
  Serial.println("Forward (75% speed)");
  analogWrite(motorPin1, 190);  // 0–255
  analogWrite(motorPin2, 0);
  delay(2000);

  Serial.println("Coast stop");
  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
  delay(1000);

  Serial.println("Reverse (100% speed)");
  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 255);
  delay(2000);

  Serial.println("Coast stop");
  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
  delay(1000);
}