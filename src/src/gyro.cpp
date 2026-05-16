#include "gyro.h"
#include <Wire.h>
#include <Arduino.h>

Gyro::Gyro(int mpuAddress) : MPU(mpuAddress) {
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
  yaw = calcYaw(deltatime);
}

float Gyro::calcYaw(float deltatime) {
  float hoekverandering = (values.z - offset.z) / 131.0f * deltatime;
  return yaw + hoekverandering;
}

void Gyro::readWire() {
  // Read two bytes per axis and combine into signed 16-bit values explicitly
  uint8_t hi, lo;

  hi = (uint8_t)Wire.read();
  lo = (uint8_t)Wire.read();
  values.x = (int16_t)((hi << 8) | lo);

  hi = (uint8_t)Wire.read();
  lo = (uint8_t)Wire.read();
  values.y = (int16_t)((hi << 8) | lo);

  hi = (uint8_t)Wire.read();
  lo = (uint8_t)Wire.read();
  values.z = (int16_t)((hi << 8) | lo);
}