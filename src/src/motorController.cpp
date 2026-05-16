#include "motorController.h"
#include <Arduino.h>
#ifdef ARDUINO_ARCH_ESP32
#include <driver/ledc.h>
#endif

MotorController::MotorController(int LU, int LD, int RU, int RD) {
  this->LU = LU;
  this->LD = LD;
  this->RU = RU;
  this->RD = RD;
  target_pitch = target_roll = target_yaw = 0;
  baseThrottle = 50;
#ifdef ARDUINO_ARCH_ESP32
  chLU = 0;
  chLD = 1;
  chRU = 2;
  chRD = 3;
#endif
}

void MotorController::init() {
#ifdef ARDUINO_ARCH_ESP32
  const int freq = 5000;
  const int resolution = 8;

  ledcSetup(chLU, freq, resolution);
  ledcSetup(chLD, freq, resolution);
  ledcSetup(chRU, freq, resolution);
  ledcSetup(chRD, freq, resolution);

  ledcAttachPin(LU, chLU);
  ledcAttachPin(LD, chLD);
  ledcAttachPin(RU, chRU);
  ledcAttachPin(RD, chRD);
#else
  pinMode(LU, OUTPUT);
  pinMode(LD, OUTPUT);
  pinMode(RU, OUTPUT);
  pinMode(RD, OUTPUT);
#endif
  setSpeed(0, 0, 0, 0);
}

void MotorController::setThrottle(int value) {
  baseThrottle = constrain(value, 0, 255);
}

void MotorController::setTargets(int pitchTarget, int rollTarget, int yawTarget) {
  target_pitch = pitchTarget;
  target_roll = rollTarget;
  target_yaw = yawTarget;
}

void MotorController::stop() {
  setSpeed(0, 0, 0, 0);
}

void MotorController::setSpeed(int LU_speed, int LD_speed, int RU_speed, int RD_speed) {
#ifdef ARDUINO_ARCH_ESP32
  ledcWrite(chLU, LU_speed);
  ledcWrite(chLD, LD_speed);
  ledcWrite(chRU, RU_speed);
  ledcWrite(chRD, RD_speed);
#else
  analogWrite(LU, LU_speed);
  analogWrite(LD, LD_speed);
  analogWrite(RU, RU_speed);
  analogWrite(RD, RD_speed);
#endif
}

void MotorController::update(const Gyro &gyro, float pitch, float roll, float deltatime) {
  // Compute errors (angle targets vs measured angles)
  error_pitch = target_pitch - pitch;
  error_roll = target_roll - roll;

  // Integrate error over time for I-term
  integral_pitch += error_pitch * deltatime;
  integral_roll += error_roll * deltatime;
  integral_pitch = constrain(integral_pitch, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  integral_roll = constrain(integral_roll, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  // Compute gyro rates (deg/s)
  float gyroRateX = ((float)gyro.values.x - gyro.offset.x) / 131.0f;
  float gyroRateY = ((float)gyro.values.y - gyro.offset.y) / 131.0f;
  float gyroRateZ = ((float)gyro.values.z - gyro.offset.z) / 131.0f;

  // PID: P on angle error, I on accumulated error, D on angular rate
  float p_term = KP * (float)error_pitch + KI * integral_pitch - KD * gyroRateY; // D-term uses gyroRateY for pitch
  float r_term = KP * (float)error_roll  + KI * integral_roll  - KD * gyroRateX; // D-term uses gyroRateX for roll

  // Yaw: use a RATE controller (no integrated yaw angle). target_yaw is treated as desired yaw rate.
  float error_yaw_rate = (float)target_yaw - gyroRateZ;
  float y_term = KP * error_yaw_rate; // use P on rate error for yaw (no integration)

  int speed_LU = constrain((int)(baseThrottle + p_term - r_term + y_term), 0, 255);
  int speed_LD = constrain((int)(baseThrottle - p_term - r_term - y_term), 0, 255);
  int speed_RU = constrain((int)(baseThrottle + p_term + r_term - y_term), 0, 255);
  int speed_RD = constrain((int)(baseThrottle - p_term + r_term + y_term), 0, 255);

  setSpeed(speed_LU, speed_LD, speed_RU, speed_RD);
}