#include "accmeter.h"
#include <Wire.h>
#include <Arduino.h>
#include <math.h>

Accelerometer::Accelerometer(int mpuAddress) : MPU(mpuAddress) {
  // constructor
}

void Accelerometer::calibrate() {
  // de startwaarden corrigeren zodanig dat je ongeveer 0 graden hebt wanneer hij plat ligt
  VectorLong sum;
  
  for(int i = 0; i < 2000; i++) {

    Wire.beginTransmission(MPU);
    Wire.write(0x3B);  // dit adres om enkel de acc waarden op te vragen
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, 1);

    readWire();

    sum += values;

    delay(2);
  }

  offset = sum / 2000.0f;

  // Bepaal automatisch welke as de zwaartekracht vasthoudt.
  float absX = fabs(offset.x);
  float absY = fabs(offset.y);
  float absZ = fabs(offset.z);

  if (absX > absY && absX > absZ) {
    offset.x -= copysignf(16384.0f, offset.x);
  } else if (absY > absX && absY > absZ) {
    offset.y -= copysignf(16384.0f, offset.y);
  } else {
    offset.z -= copysignf(16384.0f, offset.z);
  }
}

void Accelerometer::readWire() {
  // Read two bytes per axis and combine into signed 16-bit values explicitly
  uint8_t hi, lo;

  hi = (uint8_t)Wire.read();
  lo = (uint8_t)Wire.read();
  int16_t rawX = (int16_t)((hi << 8) | lo);
  values.x = rawX;

  hi = (uint8_t)Wire.read();
  lo = (uint8_t)Wire.read();
  int16_t rawY = (int16_t)((hi << 8) | lo);
  values.y = rawY;

  hi = (uint8_t)Wire.read();
  lo = (uint8_t)Wire.read();
  int16_t rawZ = (int16_t)((hi << 8) | lo);
  values.z = rawZ;

  // omzetting naar g-waarden zodat de hoekenberekening op fysieke waarden gebeurt
  const float accScale = 16384.0f; // LSB per g bij ±2g instellingen
  f.x = ((float)values.x - offset.x) / accScale;
  f.y = ((float)values.y - offset.y) / accScale;
  f.z = ((float)values.z - offset.z) / accScale;
}

void Accelerometer::update() {
  pitch = calcPitch();
  roll = calcRoll();
}

float Accelerometer::calcPitch() {
  // Pitch = rotatie rond Y-as. Gebruik X en Z componenten.
  float denom = f.y*f.y + f.z*f.z;
  if (denom < 0.0001f) denom = 0.0001f;
  return atan2(f.x, sqrt(denom)) * 180.0f / M_PI;
}

float Accelerometer::calcRoll() {
  // Roll = rotatie rond X-as. Gebruik Y en Z componenten.
  float denom = f.x*f.x + f.z*f.z;
  if (denom < 0.0001f) denom = 0.0001f;
  return atan2(-f.y, sqrt(denom)) * 180.0f / M_PI;
}