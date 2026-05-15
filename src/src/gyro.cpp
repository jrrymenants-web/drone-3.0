#include "gyro.h"
#include <Wire.h>
#include <Arduino.h>

Gyro::Gyro(int mpuAddress) : MPU(mpuAddress) {
  roll = 0;
  pitch = 0;
  yaw = 0;
}

void Gyro::calibrate() {
  VectorLong sum;
  
  for(int i = 0; i < 2000; i++) {

    Wire.beginTransmission(MPU);
    Wire.write(0x43); // dit adres omdat zo enkel de gyro waarden worden opgevraagd
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, 1);

    readWire();

    sum += values;

    delay(2);
  }

  offset = sum / 2000.0f; // delen door 2000 omdat we 2000 metingen hebben gedaan
}

void Gyro::update(float deltatime) {
  pitch = calcPitch(deltatime);
  roll = calcRoll(deltatime);
  yaw = calcYaw(deltatime);
}

float Gyro::calcPitch(float deltatime) {
  float hoekverandering = (values.x - offset.x) / 131.0f * deltatime;
  return pitch + hoekverandering;
}

float Gyro::calcRoll(float deltatime) {
  float hoekverandering = (values.y - offset.y) / 131.0f * deltatime;
  return roll + hoekverandering;
}

float Gyro::calcYaw(float deltatime) {
  float hoekverandering = (values.z - offset.z) / 131.0f * deltatime;
  return yaw + hoekverandering;
}

void Gyro::readWire() {
  values.x = ((int16_t)Wire.read() << 8) | Wire.read();
  values.y = ((int16_t)Wire.read() << 8) | Wire.read();
  values.z = ((int16_t)Wire.read() << 8) | Wire.read();
}