#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <ArduinoJson.h>
#include "vector.h"
#include "deltatime.h"
#include "gyro.h"
#include "accmeter.h"
#include "motorController.h"

#if defined(ARDUINO_ARCH_ESP32)
#include <WiFi.h>
#endif
#include <WebSocketsServer.h>
WebSocketsServer webSocket = WebSocketsServer(81);

const int MPU = 0x68; // I2C-adres van de MPU6050

#if defined(ARDUINO_ARCH_ESP32)
const int MOTOR_PIN_LU = 5;
const int MOTOR_PIN_LD = 4;
const int MOTOR_PIN_RU = 16;
const int MOTOR_PIN_RD = 17;
#else
const int MOTOR_PIN_LU = 11;
const int MOTOR_PIN_LD = 10;
const int MOTOR_PIN_RU = 9;
const int MOTOR_PIN_RD = 6;
#endif

// Variabelen voor accelerometer en gyroscoop
//alle variabelen voor de hoekberekening via gyro
DeltaTime dt;
Gyro gyro(MPU);
Accelerometer acc(MPU);
MotorController motorController(MOTOR_PIN_LU, MOTOR_PIN_LD, MOTOR_PIN_RU, MOTOR_PIN_RD);

float pitch;
float roll;
const float gyrobijdragen = 0.96f;

bool isArmed = false;
int userThrottle = 80;
int targetPitch = 0;
int targetRoll = 0;
int targetYaw = 0;

unsigned long lastCommandTime = 0;
const unsigned long FAILSAFE_MS = 1000;
const unsigned long LOOP_MICROS = 4000;

#if defined(ARDUINO_ARCH_ESP32)
const char *apSsid = "Drone-ESP32";

void handleWebSocketCommands(const String &message) {
  lastCommandTime = millis();

  StaticJsonDocument<256> doc;
  auto error = deserializeJson(doc, message);
  if (error) {
    Serial.print("JSON Parsing mislukt: ");
    Serial.println(error.c_str());
    return;
  }

  const char *type = doc["type"];
  if (!type) {
    return;
  }

  if (strcmp(type, "joystick") == 0) {
    const char *stick = doc["stick"];
    float x = doc["x"];
    float y = doc["y"];

    if (stick && strcmp(stick, "throttle") == 0) {
      targetYaw = int(x * 20.0f);
      userThrottle = constrain(int(((y + 100.0f) / 200.0f) * 255.0f), 0, 255);
      motorController.setTargets(targetPitch, targetRoll, targetYaw);
      motorController.setThrottle(userThrottle);
      Serial.printf("Throttle joystick: throttle=%d yaw=%d\n", userThrottle, targetYaw);
    } else {
      targetRoll = int(x * 20.0f);
      targetPitch = int(y * 20.0f);
      motorController.setTargets(targetPitch, targetRoll, targetYaw);
      Serial.printf("Flight joystick: pitch=%d roll=%d\n", targetPitch, targetRoll);
    }
  } else if (strcmp(type, "throttle") == 0) {
    const char *direction = doc["direction"];
    if (direction && strcmp(direction, "up") == 0) {
      userThrottle = min(userThrottle + 8, 255);
    } else if (direction && strcmp(direction, "down") == 0) {
      userThrottle = max(userThrottle - 8, 0);
    }
    motorController.setThrottle(userThrottle);
    Serial.printf("Throttle: %d\n", userThrottle);
  } else if (strcmp(type, "power") == 0) {
    bool power = doc["power"];
    isArmed = power;
    if (!isArmed) {
      motorController.stop();
      Serial.println("Disarmed");
    } else {
      Serial.println("Armed");
    }
  }
}

void startWiFi() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(apSsid);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  Serial.print("WiFi AP gestart op ");
  Serial.println(WiFi.softAPIP());
}

#endif

  // complementaire filter:   (de gyro en de acc zijn beide niet 100% betrouwbaar dus gaan we een combinatie gebruiken
  // acc, de acc gaat de gyro's drift corrigeren)
void pitchandrollcalc() {
  float gyroRateX = ((float)gyro.values.x - gyro.offset.x) / 131.0f;
  float gyroRateY = ((float)gyro.values.y - gyro.offset.y) / 131.0f;

  // Use gyroRateY for pitch integration and gyroRateX for roll integration (axis mapping fixed)
  pitch = gyrobijdragen * (pitch + gyroRateY * dt.delta) + (1.0f - gyrobijdragen) * acc.pitch;
  roll  = gyrobijdragen * (roll  + gyroRateX * dt.delta) + (1.0f - gyrobijdragen) * acc.roll;
}

void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {

  if(type == WStype_TEXT) {
    String message = String((char*)payload);

    handleWebSocketCommands(message); // jouw bestaande functie
  }
}

void setup() {
  Wire.begin();           // I2C starten
  Serial.begin(115200);
#if defined(ARDUINO_ARCH_ESP32)
  startWiFi();
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
#endif
  // MPU6050 uit slaap halen door register 0x6B op 0 te zetten

  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(   0);
  Wire.endTransmission(true);
  delay(100);
  
  Serial.println("start calibratie");
  gyro.calibrate();
  acc.calibrate();

  motorController.init();
  motorController.setTargets(targetPitch, targetRoll, targetYaw);
  motorController.setThrottle(userThrottle);

  dt.init(); // delta tijd initialiseren
  lastCommandTime = millis();
  Serial.println("calibratie voltooid, veel plezier");
}

void loop() {
  unsigned long loopStart = micros();
#if defined(ARDUINO_ARCH_ESP32)
  webSocket.loop();
#endif

  if (isArmed && millis() - lastCommandTime > FAILSAFE_MS) {
    isArmed = false;
    motorController.stop();
    Serial.println("Failsafe: geen commando ontvangen, uitgeschakeld");
  }

  // Vraag 14 bytes van accelerometer + gyro
  dt.update(); // delta tijd bijwerken ALTIJD vóór sensorlezen

  Wire.beginTransmission(MPU);
  Wire.write(0x3B); // Startregister accelerometer
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, 1);

  // sensor lezen
  acc.readWire();
  Wire.read(); Wire.read();
  gyro.readWire();
  
  // Bereken pitch en roll met de complementaire filter.
  acc.update();
  gyro.update(dt.delta); // gyro yaw bijwerken
  pitchandrollcalc();

  // Debug output niet elke keer printen om dt stabiel te houden
  static unsigned long lastDebug = 0;
  if (millis() - lastDebug >= 200) {
    lastDebug = millis();
    Serial.printf("Pitch: %.2f° | Roll: %.2f° | Yaw: %.2f° | dt: %.6f\n", pitch, roll, gyro.yaw, dt.delta);
  }

  if (!isArmed) {
    motorController.stop();
    return;
  }

  motorController.setThrottle(userThrottle);
  motorController.update(gyro, pitch, roll, dt.delta);

  unsigned long loopDuration = micros() - loopStart;
  if (loopDuration < LOOP_MICROS) {
    delayMicroseconds(LOOP_MICROS - loopDuration);
  }
}