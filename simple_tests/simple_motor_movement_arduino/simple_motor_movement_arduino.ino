const int motorPin1 = 9;   //D0
const int motorPin2 = 10;  //D1

void setup() {
  pinMode(motorPin1, OUTPUT);
  pinMode(motorPin2, OUTPUT);
}

void loop() {
  analogWrite(motorPin1, 190);
  analogWrite(motorPin2, 0);
  delay(2000);

  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
  delay(1000);

  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 255);
  delay(2000);

  analogWrite(motorPin1, 0);
  analogWrite(motorPin2, 0);
  delay(1000);
}