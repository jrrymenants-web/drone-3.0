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
  values.x = ((int16_t)Wire.read() << 8) | Wire.read();
  values.y = ((int16_t)Wire.read() << 8) | Wire.read();
  values.z = ((int16_t)Wire.read() << 8) | Wire.read();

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
  // Noemer = sqrt(Ax^2 + Az^2)
  float noemerpitch = f.x*f.x + f.z*f.z;
  if (noemerpitch < 0.0001) noemerpitch = 0.0001; // geen deling door heel kleine getallen

  // atan2 geeft hoek in rad, omzetten naar graden
  // pitch als Y-as (voorover/achterover)
  return atan2(f.y, sqrt(noemerpitch)) * 180.0 / M_PI;
}

float Accelerometer::calcRoll() {
  // Noemer = sqrt(Ay^2 + Az^2)
  float noemerroll = f.y*f.y + f.z*f.z;
  if (noemerroll < 0.0001) noemerroll = 0.0001; // geen deling door heel kleine getallen
  
  // roll als X-as (links/rechts)
  return atan2(-f.x, sqrt(noemerroll)) * 180.0 / M_PI;
}