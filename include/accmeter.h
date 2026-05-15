#ifndef ACCMETER_H
#define ACCMETER_H

#include "vector.h"

class Accelerometer {
  public:
    

    float pitch;
    float roll ;
     
    Accelerometer(int mpuAddress);

    void calibrate();
    void readWire ();
    void update   ();

  private:
    int         MPU   ;
    VectorFloat f     ;
    VectorInt   values;
    VectorFloat offset;

    float calcPitch();
    float calcRoll ();
};

#endif