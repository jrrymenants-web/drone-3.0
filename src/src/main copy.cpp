#include <Arduino.h>
#include <Wire.h>
#include <math.h>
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

#if defined(ARDUINO_ARCH_ESP32)
const char *apSsid = "Drone-ESP32";

String parseJsonString(const String &json, const char *key) {
  int idx = json.indexOf(key);
  if (idx < 0) return "";
  idx = json.indexOf(':', idx);
  if (idx < 0) return "";
  idx++;
  while (idx < json.length() && isSpace(json[idx])) idx++;
  if (idx >= json.length() || json[idx] != '"') return "";
  int start = idx + 1;
  int end = json.indexOf('"', start);
  if (end < 0) return "";
  return json.substring(start, end);
}

float parseJsonFloat(const String &json, const char *key) {
  int idx = json.indexOf(key);
  if (idx < 0) return 0.0f;
  idx = json.indexOf(':', idx);
  if (idx < 0) return 0.0f;
  idx++;
  while (idx < json.length() && isSpace(json[idx])) idx++;
  int end = idx;
  while (end < json.length() && (isDigit(json[end]) || json[end] == '-' || json[end] == '+' || json[end] == '.')) end++;
  return json.substring(idx, end).toFloat();
}

bool parseJsonBool(const String &json, const char *key) {
  int idx = json.indexOf(key);
  if (idx < 0) return false;
  idx = json.indexOf(':', idx);
  if (idx < 0) return false;
  idx++;
  while (idx < json.length() && isSpace(json[idx])) idx++;
  if (json.startsWith("true", idx)) return true;
  return false;
}

void handleWebSocketCommands(const String &message) {
  String type = parseJsonString(message, "\"type\"");
  if (type == "joystick") {
    String stick = parseJsonString(message, "\"stick\"");
    float x = parseJsonFloat(message, "\"x\"");
    float y = parseJsonFloat(message, "\"y\"");
    if (stick == "throttle") {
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
  } else if (type == "throttle") {
    String direction = parseJsonString(message, "\"direction\"");
    if (direction == "up") {
      userThrottle = min(userThrottle + 8, 255);
    } else if (direction == "down") {
      userThrottle = max(userThrottle - 8, 0);
    }
    motorController.setThrottle(userThrottle);
    Serial.printf("Throttle: %d\n", userThrottle);
  } else if (type == "power") {
    bool power = parseJsonBool(message, "\"power\"");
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

  pitch = gyrobijdragen * (pitch + gyroRateX * dt.delta) + (1.0f - gyrobijdragen) * acc.pitch;
  roll  = gyrobijdragen * (roll  + gyroRateY * dt.delta) + (1.0f - gyrobijdragen) * acc.roll;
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
  Serial.println("calibratie voltooid, veel plezier");
}

void loop() {
#if defined(ARDUINO_ARCH_ESP32)
  webSocket.loop();
#endif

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
  
  // Bereken pitch en roll met de functies
  acc.update();
  gyro.update(dt.delta); // gyro waarden bijwerken en pitch en roll berekenen op basis van gyro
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
  motorController.update(gyro, pitch, roll);
}