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

void MotorController::update(Gyro gyro, float pitch, float roll) {
  // Targets zijn 0 voor stabilisatie
  error_pitch = target_pitch - pitch;
  error_roll = target_roll - roll;
  error_yaw = target_yaw - gyro.yaw;  // Yaw komt alleen van gyro

  int p = KP * error_pitch - KD * (gyro.values.y - gyro.offset.y) / 131;
  int r = KP * error_roll - KD * (gyro.values.x - gyro.offset.x) / 131;
  int y = KP * error_yaw - KD * (gyro.values.z - gyro.offset.z) / 131;  // Yaw correctie

  // Voor quadcopter: LU en RD voor yaw (tegengesteld), etc.
  int speed_LU = constrain(baseThrottle + p - r + y, 0, 255);
  int speed_LD = constrain(baseThrottle - p - r - y, 0, 255);
  int speed_RU = constrain(baseThrottle + p + r - y, 0, 255);
  int speed_RD = constrain(baseThrottle - p + r + y, 0, 255);

  setSpeed(speed_LU, speed_LD, speed_RU, speed_RD);
}