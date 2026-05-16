#ifndef MOTORCONTROLLER_H
#define MOTORCONTROLLER_H

#include "gyro.h"

class MotorController {
  public:
    MotorController(int LU, int LD, int RU, int RD);

    void init();
    void update(const Gyro &gyro, float pitch, float roll, float deltatime);
    void setThrottle(int value);
    void setTargets(int pitchTarget, int rollTarget, int yawTarget);
    void stop();

  private:
    int LU;
    int LD;
    int RU;
    int RD;

    int target_pitch, target_roll, target_yaw;
    int error_pitch, error_roll, error_yaw;
    int baseThrottle;

    float integral_pitch = 0.0f;
    float integral_roll = 0.0f;

#ifdef ARDUINO_ARCH_ESP32
    int chLU;
    int chLD;
    int chRU;
    int chRD;
#endif

    const float KP = 2.0;
    const float KI = 0.05;
    const float KD = 0.5;
    const float INTEGRAL_LIMIT = 50.0f;

    void setSpeed(int LU_speed, int LD_speed, int RU_speed, int RD_speed);
};

#endif