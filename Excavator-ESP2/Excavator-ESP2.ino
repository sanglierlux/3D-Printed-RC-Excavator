/*
  RC excavator, program of the SECOND ESP32 (ESP2) - version V2
  Based on Mini_Excavator_Esp2 by ProfBoots (github.com/ProfBoots/3D-Printed-RC-Excavator).

  ESP2 is the ESP32 on the left, on the side of the servo connectors and AUX2. It has no
  controller: it gets its orders from ESP1 over the serial link and drives the tracks, the dipper
  and the bucket. The buttons are explained at the top of the program Excavator.ino.

  SAFETY: THE MOTORS OF ESP2 STOP BY THEMSELVES
    - when ESP1 is silent for ORDER_TIMEOUT_MS
    - when this program hangs. The ESP32 then restarts after a few seconds.
    After a stop or a restart, the controls have to be released first.

  WIFI MODE
    ESP1 decides. Once it is connected to WiFi, ESP2 joins the same network. It shows up in the
    Arduino IDE under the name of the excavator followed by "-2", for example excavator-1a2b-2.
    LED of ESP2: steady blinking = connecting, one flash every 2 s = ready, very fast = upload in
    progress. It is on GPIO 2, like connector AUX3.

  ARDUINO IDE SETTINGS
    Board:             esp32 (Espressif) > ESP32 Dev Module.
                       NOT esp32_bluepad32: the controller could connect to this ESP32.
    Partition Scheme:  Minimal SPIFFS (1.9MB APP with OTA)
    Password:          the same Secrets.h as in the Excavator folder

  First upload over USB: take this ESP32 off the board, because the two ESP32s and USB share the
  same wires.
*/

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Ticker.h>
#include <WiFi.h>
#include <esp_task_wdt.h>

#include "ExcavatorLink.h"

#if __has_include(<Bluepad32.h>)
#error "Pour ESP2, choisir la carte ESP32 Dev Module sous esp32 (Espressif), pas sous esp32_bluepad32."
#endif

// ---------- Settings ----------

// The password for uploads over WiFi goes in Secrets.h, which git ignores:
//   const char *UPDATE_PASSWORD = "your password";
#if __has_include("Secrets.h")
#include "Secrets.h"
#else
const char *UPDATE_PASSWORD = "change-me";
#endif

const unsigned long ORDER_TIMEOUT_MS = 250;  // motors stopped after this long without orders
const unsigned long FREEZE_STOP_MS = 500;    // motors stopped when the program hangs
const int FREEZE_RESTART_SECONDS = 5;
const unsigned long WIFI_RETRY_MS = 20000;
const unsigned long WIFI_ALONE_MS = 180000;  // ESP1 silent in WiFi mode: back to driving
const int UPLOAD_TIMEOUT_MS = 10000;

// ---------- Pins ----------

struct Motor {
  uint8_t pin0, pin1;
  uint8_t channel0, channel1;
};

// In the order of the received orders. The names are the ones printed on the board.
const int MOTOR_COUNT = 4;
const Motor motors[MOTOR_COUNT] = {
  { 12, 13, 0, 1 },  // RT-MTR
  { 18, 19, 2, 3 },  // LT-MTR
  { 26, 25, 4, 5 },  // DIPPER
  { 32, 33, 6, 7 },  // CURL, bucket
};

// Connectors AUX3 (GPIO 2 and 4) and AUX2 (GPIO 16 and 17), free for now
const uint8_t sparePins[] = { 2, 4, 16, 17 };

const int PWM_FREQUENCY = 1000;
const int PWM_BITS = 8;

// ---------- State ----------

Ticker freezeCheck;
Ticker wifiLed;

bool moving = false;
bool waitForNeutral = true;  // an "all stopped" order is required before moving
unsigned long lastOrderTime = 0;
unsigned long lastHelloTime = 0;
volatile unsigned long lastLoopTime = 0;
volatile bool wasFrozen = false;

enum WifiState { WIFI_INACTIVE, WIFI_CONNECTING, WIFI_READY, WIFI_UPLOADING };
volatile WifiState wifiState = WIFI_INACTIVE;
String wifiName, wifiSsid, wifiPassword;
unsigned long wifiConnectStart = 0;
unsigned long lastWifiOrder = 0;

// ---------- Log ----------

// ESP1 copies it into the Bluetooth log
void logEvent(const char *format, ...) {
  char line[140] = "L";
  va_list arguments;
  va_start(arguments, format);
  vsnprintf(line + 1, sizeof(line) - 1, format, arguments);
  va_end(arguments);
  sendFrame(line);
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "mise sous tension";
    case ESP_RST_SW: return "redemarrage par le programme";
    case ESP_RST_BROWNOUT: return "BROWNOUT, chute de tension";
    case ESP_RST_PANIC: return "PLANTAGE";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "WATCHDOG, programme bloque";
    default: return "autre";
  }
}

// ---------- Motors ----------

// Espressif's esp32 package changed these functions from version 3 on
void writePwm(uint8_t pin, uint8_t channel, int value) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, value);
#else
  ledcWrite(channel, value);
#endif
}

void setupPwm(uint8_t pin, uint8_t channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, PWM_FREQUENCY, PWM_BITS, channel);
#else
  ledcSetup(channel, PWM_FREQUENCY, PWM_BITS);
  ledcAttachPin(pin, channel);
#endif
  writePwm(pin, channel, 0);
}

void setMotor(const Motor &motor, int power) {
  power = constrain(power, -255, 255);
  writePwm(motor.pin0, motor.channel0, power > 0 ? power : 0);
  writePwm(motor.pin1, motor.channel1, power < 0 ? -power : 0);
}

void stopAllMotors() {
  moving = false;
  for (const Motor &motor : motors) setMotor(motor, 0);
}

void processMotorOrder(const char *text) {
  int power[MOTOR_COUNT];
  if (sscanf(text, "M%d,%d,%d,%d", &power[0], &power[1], &power[2], &power[3]) != MOTOR_COUNT) return;
  lastOrderTime = millis();
  bool wantsToMove = power[0] || power[1] || power[2] || power[3];
  if (!wantsToMove) waitForNeutral = false;
  if (waitForNeutral) return;
  moving = wantsToMove;
  for (int i = 0; i < MOTOR_COUNT; i++) setMotor(motors[i], power[i]);
}

// ---------- Protection ----------

// Called by a timer that keeps running even when loop() hangs
void stopIfFrozen() {
  unsigned long last = lastLoopTime;
  if (millis() - last < FREEZE_STOP_MS) return;
  wasFrozen = true;
  for (const Motor &motor : motors) setMotor(motor, 0);
}

void startFreezeProtection() {
  lastLoopTime = millis();
  freezeCheck.attach_ms(50, stopIfFrozen);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t config = {};
  config.timeout_ms = FREEZE_RESTART_SECONDS * 1000;
  config.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&config) != ESP_OK) esp_task_wdt_init(&config);
#else
  esp_task_wdt_init(FREEZE_RESTART_SECONDS, true);
#endif
  esp_task_wdt_add(nullptr);
}

void stopFreezeProtection() {
  freezeCheck.detach();
  esp_task_wdt_delete(nullptr);
}

// ---------- WiFi mode ----------

// GPIO 2 and 4 go to the same driver channel (AUX3). At the same level they can't turn a
// motor.
void updateWifiLed() {
  unsigned long now = millis();
  bool on = false;
  switch (wifiState) {
    case WIFI_CONNECTING: on = (now / 250) % 2; break;
    case WIFI_READY: on = now % 2000 < 150; break;
    case WIFI_UPLOADING: on = (now / 60) % 2; break;
    case WIFI_INACTIVE: break;
  }
  digitalWrite(2, on);
  digitalWrite(4, on);
}

void connectWifi() {
  wifiState = WIFI_CONNECTING;
  wifiConnectStart = millis();
  WiFi.disconnect();
  WiFi.begin(wifiSsid.c_str(), wifiPassword.c_str());
}

void processWifiOrder(const char *text) {
  lastWifiOrder = millis();
  if (wifiState != WIFI_INACTIVE) return;
  if (!readWifiFrame(text, UPDATE_PASSWORD, wifiSsid, wifiPassword, wifiName)) {
    static unsigned long lastWarning = 0;
    if (lastWarning == 0 || millis() - lastWarning > 30000) {
      lastWarning = millis();
      logEvent("WiFi refuse : Secrets.h n'est pas le meme dans les deux programmes");
    }
    return;
  }
  stopAllMotors();
  waitForNeutral = true;
  stopFreezeProtection();
  logEvent("Mode WiFi, moteurs coupes");
  WiFi.persistent(false);
  WiFi.setHostname(wifiName.c_str());
  WiFi.mode(WIFI_STA);
  ArduinoOTA.setHostname(wifiName.c_str());
  ArduinoOTA.setPassword(UPDATE_PASSWORD);
  ArduinoOTA.setTimeout(UPLOAD_TIMEOUT_MS);
  ArduinoOTA.onStart([]() {
    wifiState = WIFI_UPLOADING;
    logEvent("Envoi commence");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    wifiState = WIFI_READY;
    logEvent("Envoi echoue, erreur %u. Vous pouvez recommencer", (unsigned int)error);
  });
  wifiLed.attach_ms(20, updateWifiLed);
  connectWifi();
}

void loopWifiMode() {
  bool connected = WiFi.status() == WL_CONNECTED;
  if (wifiState == WIFI_CONNECTING) {
    if (connected) {
      wifiState = WIFI_READY;
      ArduinoOTA.begin();
      logEvent("Pret pour un envoi, port %s, adresse %s", wifiName.c_str(), WiFi.localIP().toString().c_str());
    } else if (millis() - wifiConnectStart > WIFI_RETRY_MS) {
      connectWifi();
    }
  } else if (wifiState == WIFI_READY) {
    if (connected) {
      ArduinoOTA.handle();  // stays here during an upload, then restarts
    } else {
      ArduinoOTA.end();
      connectWifi();
    }
  }
  if (millis() - lastWifiOrder > WIFI_ALONE_MS) ESP.restart();
  delay(2);
}

// ---------- Setup and loop ----------

void setup() {
  // First, so that nothing moves at startup
  for (const Motor &motor : motors) {
    pinMode(motor.pin0, OUTPUT);
    pinMode(motor.pin1, OUTPUT);
    digitalWrite(motor.pin0, LOW);
    digitalWrite(motor.pin1, LOW);
  }
  for (uint8_t pin : sparePins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  for (const Motor &motor : motors) {
    setupPwm(motor.pin0, motor.channel0);
    setupPwm(motor.pin1, motor.channel1);
  }
  logEvent("Programme %s, cause du demarrage : %s", EXCAVATOR_VERSION, resetReason());
  if (strcmp(UPDATE_PASSWORD, "change-me") == 0) logEvent("ATTENTION : pas de Secrets.h, mot de passe WiFi par defaut");
  startFreezeProtection();
}

void loop() {
  if (wifiState == WIFI_INACTIVE) {
    lastLoopTime = millis();
    esp_task_wdt_reset();
    if (wasFrozen) {
      wasFrozen = false;
      waitForNeutral = true;
      stopAllMotors();
      logEvent("Programme bloque un moment, moteurs arretes");
    }
  }

  char text[LINK_FRAME_MAX];
  while (readFrame(text, sizeof(text))) {
    if (text[0] == 'M') {
      if (wifiState != WIFI_INACTIVE) ESP.restart();  // ESP1 is back in driving mode
      processMotorOrder(text);
    } else if (text[0] == 'W') {
      processWifiOrder(text);
    }
  }

  if (moving && millis() - lastOrderTime > ORDER_TIMEOUT_MS) {
    stopAllMotors();
    waitForNeutral = true;
    logEvent("Plus d'ordres d'ESP1, moteurs arretes");
  }

  if (millis() - lastHelloTime >= 1000) {
    lastHelloTime = millis();
    char hello[20];
    snprintf(hello, sizeof(hello), "S%s", EXCAVATOR_VERSION);
    sendFrame(hello);
  }

  if (wifiState != WIFI_INACTIVE) loopWifiMode();
  else delay(1);
}
