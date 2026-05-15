
// A vector with X, Y and Z components. Allows for easy math operations on vectors, such as addition, subtraction, multiplication and division.
#ifndef VECTOR_H
#define VECTOR_H

class VectorInt {
  public:
    int x;
    int y;
    int z;

    VectorInt() {
      this->x = 0;
      this->y = 0;
      this->z = 0;
    }
};

class VectorFloat {
  public:
    float x;
    float y;
    float z;

    VectorFloat() {
      this->x = 0;
      this->y = 0;
      this->z = 0;
    }
};

class VectorLong {
  public:
    long x;
    long y;
    long z;

    VectorLong() {
      this->x = 0;
      this->y = 0;
      this->z = 0;
    }

    // Overload the + operator to add two VectorInt objects together and return a new VectorLong object
    VectorLong operator+(const VectorInt& other) {
      VectorLong result;
      result.x = this->x + other.x;
      result.y = this->y + other.y;
      result.z = this->z + other.z;
      return result;
    }

    // Overload the / operator to divide a VectorLong object by a scalar value and return a new VectorFloat object
    // This version is more efficient because it avoids creating a temporary VectorLong object when dividing by a scalar value
    void operator+=(const VectorInt& other) {
      this->x += other.x;
      this->y += other.y;
      this->z += other.z;
    }

    // Overload the / operator to divide a VectorLong object by a scalar value and return a new VectorFloat object
    VectorFloat operator/(const float scalar) {
      VectorFloat result;
      result.x = this->x / scalar;
      result.y = this->y / scalar;
      result.z = this->z / scalar;
      return result;
    }
};  
#endif