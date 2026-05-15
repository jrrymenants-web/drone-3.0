# ifndef GYRO_H
# define GYRO_H

#include "vector.h"

class Gyro {
  public:
    VectorInt values;
    VectorFloat offset;

    float pitch;
    float roll;
    float yaw;

    Gyro(int mpuAddress);

    void calibrate();
    void readWire();
    void update(float deltatime);

  private:
    int MPU;

    float calcPitch(float deltatime);
    float calcRoll(float deltatime);
    float calcYaw(float deltatime);
};

#endif