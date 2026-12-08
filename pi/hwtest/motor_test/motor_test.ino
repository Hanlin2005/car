// Motor test firmware for the Arduino Uno, driven by hwtest.py on the Pi over USB.
// The motors are OFF at power-up and only run while commands keep arriving.
//
// Pi -> Uno:  "M <left> <right>\n"   each -255..255, + is forward
// Uno -> Pi:  "E <leftTicks> <rightTicks>\n"  ten times a second

// Checked on the car (2026-12-08): the left motor is on DRV8833 channel B and the right on
// channel A, and each runs forward with its pins the other way round from the old car.
const int LEFT_IN1 = 9, LEFT_IN2 = 10;    // forward, backward
const int RIGHT_IN1 = 5, RIGHT_IN2 = 6;
const int LEFT_ENC_A = 4, LEFT_ENC_B = 3;
const int RIGHT_ENC_A = 11, RIGHT_ENC_B = 12;
const int LEFT_ENC_SIGN = -1;             // worked out from the old wiring: forward should count up
const int RIGHT_ENC_SIGN = 1;

const unsigned long STOP_AFTER_MS = 300;  // no command for this long: motors off

long leftTicks = 0, rightTicks = 0;
int lastLeftA, lastRightA;
char line[24];
byte length = 0;
unsigned long lastCommand = 0, lastReport = 0;

void setPair(int in1, int in2, int power) {
  power = constrain(power, -255, 255);
  analogWrite(in1, power > 0 ? power : 0);
  analogWrite(in2, power < 0 ? -power : 0);
}

void drive(int left, int right) {
  setPair(LEFT_IN1, LEFT_IN2, left);
  setPair(RIGHT_IN1, RIGHT_IN2, right);
}

void readEncoders() {
  int a = digitalRead(LEFT_ENC_A);
  if (a != lastLeftA) {
    leftTicks += (digitalRead(LEFT_ENC_B) != a) ? LEFT_ENC_SIGN : -LEFT_ENC_SIGN;
    lastLeftA = a;
  }
  a = digitalRead(RIGHT_ENC_A);
  if (a != lastRightA) {
    rightTicks += (digitalRead(RIGHT_ENC_B) != a) ? RIGHT_ENC_SIGN : -RIGHT_ENC_SIGN;
    lastRightA = a;
  }
}

void handleLine() {
  if (line[0] != 'M' || line[1] != ' ') return;
  char *rest;
  long left = strtol(line + 2, &rest, 10);
  if (rest == line + 2) return;
  char *end;
  long right = strtol(rest, &end, 10);
  if (end == rest) return;
  drive((int)left, (int)right);
  lastCommand = millis();
}

void setup() {
  const int outputs[] = {LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2};
  for (int pin : outputs) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  const int inputs[] = {LEFT_ENC_A, LEFT_ENC_B, RIGHT_ENC_A, RIGHT_ENC_B};
  for (int pin : inputs) pinMode(pin, INPUT_PULLUP);
  lastLeftA = digitalRead(LEFT_ENC_A);
  lastRightA = digitalRead(RIGHT_ENC_A);
  Serial.begin(115200);
  Serial.println("motor_test ready");
}

void loop() {
  readEncoders();   // polled, so nothing here may block

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[length] = 0;
      handleLine();
      length = 0;
    } else if (length < sizeof(line) - 1) {
      line[length++] = c;
    }
  }

  unsigned long now = millis();
  if (now - lastCommand > STOP_AFTER_MS) drive(0, 0);

  if (now - lastReport >= 100) {
    lastReport = now;
    Serial.print("E ");
    Serial.print(leftTicks);
    Serial.print(' ');
    Serial.println(rightTicks);
  }
}
