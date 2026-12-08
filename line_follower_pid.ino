#include <Arduino.h>

const int IR_PINS[5] = {A0, A1, A2, A3, A4};
const int PWMA = 9, AIN1 = 4, AIN2 = 5;   // Left Motor
const int STBY = 6;                       // Hardware motor enable
const int BIN1 = 7, BIN2 = 8, PWMB = 10;  // Right Motor

const unsigned long LOOP_US = 10000;      // 10 ms = 100 Hz (Delta t = 0.01 s)
const float DT = 0.01f;
const int BASE_PWM = 140, MAX_PWM = 220;
const float KP = 55.0f, KI = 0.5f, KD = 0.8f;
const float INTEGRAL_MAX = 50.0f;
const unsigned long LINE_LOST_MS = 400;

int rMin[5], rMax[5];
float integral = 0.0f, prevError = 0.0f;
unsigned long lastLoopUs = 0, lastSeenMs = 0;

void setMotors(int leftPwm, int rightPwm) {
  auto drive = [](int pwmPin, int in1, int in2, int spd) {
    spd = constrain(spd, -MAX_PWM, MAX_PWM);
    digitalWrite(in1, spd >= 0 ? HIGH : LOW);
    digitalWrite(in2, spd >= 0 ? LOW : HIGH);
    analogWrite(pwmPin, abs(spd));
  };
  drive(PWMA, AIN1, AIN2, leftPwm);
  drive(PWMB, BIN1, BIN2, rightPwm);
}

void calibrateSensors(unsigned long durationMs) {
  for (int i = 0; i < 5; i++) { rMin[i] = 1023; rMax[i] = 0; }
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    for (int i = 0; i < 5; i++) {
      int val = analogRead(IR_PINS[i]);
      if (val < rMin[i]) rMin[i] = val;
      if (val > rMax[i]) rMax[i] = val;
    }
  }
}

void setup() {
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); pinMode(LED_BUILTIN, OUTPUT);

  digitalWrite(STBY, LOW);
  digitalWrite(LED_BUILTIN, HIGH);
  calibrateSensors(4000);
  digitalWrite(LED_BUILTIN, LOW);
  digitalWrite(STBY, HIGH);

  lastLoopUs = micros();
  lastSeenMs = millis();
}

void loop() {
  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < LOOP_US) return;
  lastLoopUs += LOOP_US;

  float weights[5] = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f};
  float weightedSum = 0.0f, totalSignal = 0.0f;

  for (int i = 0; i < 5; i++) {
    int span = max(1, rMax[i] - rMin[i]);
    float norm = constrain((float)(analogRead(IR_PINS[i]) - rMin[i]) / span, 0.0f, 1.0f);
    weightedSum += norm * weights[i];
    totalSignal += norm;
  }

  if (totalSignal > 0.25f) {
    lastSeenMs = millis();
    digitalWrite(STBY, HIGH);
  } else if (millis() - lastSeenMs > LINE_LOST_MS) {
    setMotors(0, 0);
    digitalWrite(STBY, LOW);
    integral = 0.0f;
    return;
  }

  float error = (totalSignal > 0.25f) ? (weightedSum / totalSignal) : prevError;
  integral = constrain(integral + error * DT, -INTEGRAL_MAX, INTEGRAL_MAX);
  float derivative = (error - prevError) / DT;
  prevError = error;

  float turn = (KP * error) + (KI * integral) + (KD * derivative);
  setMotors(BASE_PWM - (int)turn, BASE_PWM + (int)turn);
}
