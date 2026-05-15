#include "deltatime.h"
#include <Arduino.h>

void DeltaTime::init() {
  this->vorigetijd = micros(); // vorige tijd in microseconden
  this->huidigetijd = micros(); // huidige tijd in microseconden
  this->delta = 0.0f; // delta tijd in seconden
}

void DeltaTime::update() {
  this->huidigetijd = micros(); // huidige tijd in microseconden
  unsigned long diff = this->huidigetijd - this->vorigetijd;
  this->delta = diff / 1000000.0f; // delta tijd in seconden
  if (this->delta > 0.05f) {
    this->delta = 0.05f; // voorkom grote jumps door langzame loops
  }
  if (this->delta < 0.000001f) {
    this->delta = 0.000001f; // veiligheid voor te kleine waarden
  }
  this->vorigetijd = this->huidigetijd; // vorige tijd wordt huidige tijd
}