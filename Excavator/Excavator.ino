/*
  RC excavator, program of the MAIN ESP32 (ESP1) - version V2
  Same structure as the wheel loader V16 (github.com/sanglierlux/Mini-Wheel-Loader).
  Based on the sketch by ProfBoots (github.com/ProfBoots/3D-Printed-RC-Excavator).

  THE BOARD CARRIES TWO ESP32s, SO THERE ARE TWO PROGRAMS
    ESP1, on the right, on the power switch side: this program. It receives the controller.
    ESP2, on the left, on the servo connector side: program Excavator-ESP2.
    Both must have the same version. The log warns when they don't.

  BUTTONS (PS4 controller)
    L = left, R = right. 1 = upper button, 2 = lower trigger, 3 = stick pressed in.

    Left stick
      Left/right                Turret
      Up/down                   Dipper (the middle arm)
      L3, stick pressed in      Second light output (AUX-LGHTS)
    Right stick
      Up/down                   Boom (the big arm)
      Left/right                Bucket
      R3, stick pressed in      Cab lights (CAB-LGHTS)
    Rear edge, index fingers
      L1 / R1  (buttons)        Left / right track FORWARD, soft start
      L2 / R2  (triggers)       Left / right track BACKWARD, the harder you press, the faster
    D-pad
      Up/down, held             Thumb
      Left/right, 3 quick presses: quick coupler, one position / the other
    Right-hand buttons, held
      Square / Circle           Claw rotation
      Triangle / Cross          Open or close the claw
    Middle
      Options (right of the pad)     Slow mode, 1 rumble = on, 2 = off
      Share + Options, 3 s           Stop driving and go to WiFi mode
      PS (between the sticks)        Turn the controller on; hold 10 s: turn it off.
                                     In WiFi mode: back to driving
      3 rumbles on their own         Controller battery low, charge it
      Share + PS                     Pairing: hold until the light flashes quickly

  SAFETY: THE MOTORS STOP BY THEMSELVES
    - when the controller is off or silent for SIGNAL_TIMEOUT_MS
    - when fewer than MIN_MESSAGES_PER_SECOND arrive, because orders would come late
    - when the program hangs. The ESP32 then restarts after a few seconds.
    These stops are immediate, without the soft stopping ramp.
    After that, release all sticks and buttons before moving again.
    ESP2 has its own safety: without orders from ESP1, it stops its motors.

  BOOT BUTTON OF ESP1
    While driving:    short press   WiFi mode
                      5 s           Forget all paired controllers
    In WiFi mode:     short press   Back to driving
                      5 s           Setup page, for example for another network

  NAME
    One name for WiFi, Bluetooth and the network port: "excavator-" and the last 4 characters of
    the MAC address of ESP1, for example excavator-1a2b. ESP2 uses the same name followed by
    "-2". The log shows it at startup.

  WIFI MODE
    WiFi and the controller share the same radio, and WiFi slows the controller down. So WiFi is
    off while driving, and the controls are off during WiFi.
    The excavator joins the saved network. If it can't, it opens a network with its own name,
    without a password: join it with a phone, the setup page opens.
    ESP2 gets the network from ESP1, there is nothing to set up for it.

    LED of ESP1                     CAB and AUX lights      Meaning
    Steady blinking                 Same as the LED         Connecting to WiFi
    Two short flashes, pause        Taking turns            Setup page open
    One short flash every 2 s       Same as the LED         Connected, ready for an upload
    Very fast                       Same as the LED         Upload in progress

    The LED shares GPIO 2 with the thumb motor: while driving, it follows that motor.
    (Some ESP32 boards don't have this LED.)

  UPLOAD OVER WIFI
    Go to WiFi mode. Choose the network port in the Arduino IDE and enter UPDATE_PASSWORD.
      excavator-1a2b      program Excavator,       board esp32_bluepad32
      excavator-1a2b-2    program Excavator-ESP2,  board esp32 (Espressif)
    Upload ESP2 FIRST: after the upload of ESP1, the excavator goes back to driving.

  FIRST UPLOAD OVER USB
    Take each ESP32 off the board. The two ESP32s and USB share the same wires.

  LIVE LOG OVER BLUETOOTH
    Works while driving. Connect to "excavator-..." with a Bluetooth LE terminal that knows the
    Nordic UART service: Bluefruit Connect (phone) or NeutralNUS Terminal (PC).
    The same text comes out on USB at 115200. USB lines that start with ~ are the orders for
    ESP2. No Bluetooth log in WiFi mode.
    The log is in French. "ecart" is the longest wait between two controller messages, "msg/s"
    the number of messages per second (about 150 with a PS4 controller). "batterie" is the
    controller's; the battery of the excavator is not measured.

  ARDUINO IDE SETTINGS
    Board:             esp32_bluepad32 > ESP32 Dev Module (version 4.1.0)
    Partition Scheme:  Minimal SPIFFS (1.9MB APP with OTA)
    Libraries:         ESP32Servo 6.0.0 (Kevin Harrington), WiFiManager 2.0.17 (tzapu)
*/

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Bluepad32.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <Ticker.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <esp_bt.h>
#include <esp_task_wdt.h>

#include "BleLog.h"
#include "ExcavatorLink.h"

#if ESP_ARDUINO_VERSION_MAJOR != 2
#error "Choisir la carte sous esp32_bluepad32 (version 4.1.0), pas sous esp32."
#endif

// ---------- Settings you can change ----------

const char *EXCAVATOR_NAME = "excavator";  // the last 4 characters of the MAC address are added
// Needed for an upload over WiFi. The real password goes in Secrets.h, which git ignores:
//   const char *UPDATE_PASSWORD = "your password";
// Copy the same Secrets.h into the Excavator-ESP2 folder.
#if __has_include("Secrets.h")
#include "Secrets.h"
#else
const char *UPDATE_PASSWORD = "change-me";
#endif

// A movement goes the wrong way: set its line to true.
// SWAP_TRACKS: L1 and L2 drive the right track? Set it to true. As in the original sketch, L1
// and L2 go to connector RT-MTR, R1 and R2 to LT-MTR.
const bool SWAP_TRACKS = false;
const bool REVERSE_LEFT_TRACK = false;
const bool REVERSE_RIGHT_TRACK = false;
const bool REVERSE_TURRET = false;
const bool REVERSE_BOOM = false;
const bool REVERSE_DIPPER = false;
const bool REVERSE_BUCKET = false;
const bool REVERSE_THUMB = false;
const bool REVERSE_CLAW_ROTATION = false;

const int SLOW_MODE_PERCENT = 45;

// Time from standstill to full speed, and to stop. Higher = softer
const int TRACK_ACCEL_MS = 600;
const int TRACK_BRAKE_MS = 250;
const int TURRET_ACCEL_MS = 1500;
const int TURRET_BRAKE_MS = 700;  // so the turret keeps moving a little after the stick is released
const int ARM_ACCEL_MS = 350;  // boom, dipper, bucket, thumb and claw rotation
const int ARM_BRAKE_MS = 120;

// Lowest power (0 to 255) sent as soon as a movement is asked for. A motor whines without
// moving: raise it. It starts too fast: lower it.
const int TRACK_MIN_POWER = 50;
const int ARM_MIN_POWER = 60;

// Stick dead zone (out of 512). Large enough not to move two cylinders at the same time
const int STICK_DEADZONE = 90;
const int TRIGGER_DEADZONE = 40;  // out of 1023

// Softness of the turret stick. 1 = the speed follows the stick; 2 = slower and more precise in
// the first part of the travel, with the same top speed. Higher = softer still
const float TURRET_CURVE = 2.0;

// The turret needs more power to start than to keep turning. So each start begins with a short
// kick, then the power drops to what the stick asks for (0 to 255).
// It does not start: raise KICK_POWER, then KICK_MS. It jumps at the start: lower them.
// It starts, then stops with a small stick movement: raise MIN_POWER.
// It is too fast with the stick all the way: lower MAX_POWER.
const int TURRET_KICK_POWER = 90;
const int TURRET_KICK_MS = 0;  // 0 = no kick
const int TURRET_MIN_POWER = 25;
const int TURRET_MAX_POWER = 255;

// Slow pulses, with the motor braked in between: each pulse is strong enough to beat the
// friction, and the speed follows the power much better than with fast pulses and a freewheeling
// motor. The turret vibrates or hums: raise the frequency. It lacks force at low speed: lower it.
const int TURRET_PWM_FREQUENCY = 100;  // the other motors use PWM_FREQUENCY
const bool TURRET_BRAKE_PWM = true;    // false = freewheeling

// Claw servo, in degrees
const float CLAW_MIN = 10;
const float CLAW_MAX = 170;
const float CLAW_SPEED = 60;  // degrees per second

// Quick coupler servo, in degrees (values of the original sketch). It does not move at power-on,
// so it can't drop the tool.
const int COUPLER_LEFT = 10;
const int COUPLER_RIGHT = 170;

// The motors stop when nothing arrives for this long
const unsigned long SIGNAL_TIMEOUT_MS = 250;
// A PS4 controller sends about 150 messages per second. Far fewer: orders arrive late
const int MIN_MESSAGES_PER_SECOND = 50;
const unsigned long LINK_CHECK_MS = 500;

const int LOW_BATTERY_PERCENT = 10;  // of the controller
const unsigned long BATTERY_WARNING_MINUTES = 5;

const unsigned long FREEZE_STOP_MS = 500;  // motors stopped when the program hangs
const int FREEZE_RESTART_SECONDS = 5;

const unsigned long WIFI_MODE_MINUTES = 30;           // then back to driving
const unsigned long WIFI_BUTTONS_MS = 3000;           // how long to hold Share + Options
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 30000;  // then the setup page opens
const int UPLOAD_TIMEOUT_MS = 10000;                  // longest pause during an upload

// ---------- Pins (Excavator 2.0 board) ----------

#define cabLightsPin 32
#define auxLightsPin 33
#define couplerServoPin 23
#define clawServoPin 22
#define bootButtonPin 0

const int PWM_FREQUENCY = 1000;
const int PWM_BITS = 12;  // a frequency of 100 Hz needs more than 8 bits
const int PWM_FULL = (1 << PWM_BITS) - 1;

// Two PWM channels per motor. ESP32Servo takes channels 0 and 1; 8 and 9 share its timer, so
// those four stay free.
struct Motor {
  uint8_t pin0, pin1;
  uint8_t channel0, channel1;
  int frequency;
  bool brakePwm;  // brakes between two pulses instead of freewheeling
};

const Motor boomMotor = { 16, 17, 2, 3, PWM_FREQUENCY, false };                      // M-BOOM and M-BOOM1, two cylinders together
const Motor turretMotor = { 13, 12, 4, 5, TURRET_PWM_FREQUENCY, TURRET_BRAKE_PWM };  // PIVOT
const Motor thumbMotor = { 4, 2, 6, 7, PWM_FREQUENCY, false };                       // THUMB
const Motor clawMotor = { 25, 26, 10, 11, PWM_FREQUENCY, false };                    // AUX1
const Motor *const motors[] = { &boomMotor, &turretMotor, &thumbMotor, &clawMotor };
// The tracks, the dipper and the bucket are on ESP2

const float SERVO_PULSE_0 = 544;  // microseconds at 0 degrees, like ESP32Servo
const float SERVO_PULSE_180 = 2400;

// ---------- State ----------

// A movement: the requested speed, and the current speed that follows it smoothly
struct Motion {
  int minPower, maxPower;
  int accelMs, brakeMs;
  bool reversed;
  float target;  // -255 to 255
  float speed;   // -255 to 255
  int power;     // what the motor gets
  int kickPower, kickMs;  // short push at each start
  int kickLeft;           // what remains of it, in ms
  int restMs;             // how long it has been standing still
  int lastDirection;
};

Motion leftTrack = { TRACK_MIN_POWER, 255, TRACK_ACCEL_MS, TRACK_BRAKE_MS, REVERSE_LEFT_TRACK, 0, 0, 0 };
Motion rightTrack = { TRACK_MIN_POWER, 255, TRACK_ACCEL_MS, TRACK_BRAKE_MS, REVERSE_RIGHT_TRACK, 0, 0, 0 };
Motion turret = { TURRET_MIN_POWER, TURRET_MAX_POWER, TURRET_ACCEL_MS, TURRET_BRAKE_MS, REVERSE_TURRET, 0, 0, 0,
                  TURRET_KICK_POWER, TURRET_KICK_MS };
Motion boom = { ARM_MIN_POWER, 255, ARM_ACCEL_MS, ARM_BRAKE_MS, REVERSE_BOOM, 0, 0, 0 };
Motion dipper = { ARM_MIN_POWER, 255, ARM_ACCEL_MS, ARM_BRAKE_MS, REVERSE_DIPPER, 0, 0, 0 };
Motion bucket = { ARM_MIN_POWER, 255, ARM_ACCEL_MS, ARM_BRAKE_MS, REVERSE_BUCKET, 0, 0, 0 };
Motion thumb = { ARM_MIN_POWER, 255, ARM_ACCEL_MS, ARM_BRAKE_MS, REVERSE_THUMB, 0, 0, 0 };
Motion clawRotation = { ARM_MIN_POWER, 255, ARM_ACCEL_MS, ARM_BRAKE_MS, REVERSE_CLAW_ROTATION, 0, 0, 0 };
Motion *const motions[] = { &leftTrack, &rightTrack, &turret, &boom, &dipper, &bucket, &thumb, &clawRotation };
unsigned long lastMotionUpdate = 0;

Servo couplerServo;
Servo clawServo;
Preferences settings;
WiFiManager wifiManager;
Ticker wifiLights;
Ticker freezeCheck;

ControllerPtr controller = nullptr;
unsigned long lastInputTime = 0;
bool signalLost = true;

bool linkWeak = true;        // until enough messages arrive
bool waitForNeutral = true;  // everything has to be released once
int linkMessages = 0;
unsigned long linkCheckStart = 0;

volatile unsigned long lastLoopTime = 0;
volatile bool wasFrozen = false;
bool freezeProtection = false;

enum WifiState { WIFI_CONNECTING, WIFI_SETUP_PAGE, WIFI_READY, WIFI_UPLOADING };
String excavatorName;

bool wifiMode = false;  // chosen at startup, the controls are off when it is true
volatile WifiState wifiState = WIFI_CONNECTING;
unsigned long wifiModeStart = 0;
unsigned long wifiConnectStart = 0;
bool wifiWasConnected = false;
unsigned long lastWifiFrame = 0;

// Orders for ESP2
int sentPower[4] = { 0, 0, 0, 0 };
unsigned long lastMotorFrame = 0;
unsigned long lastMovingOrder = 0;
unsigned long lastSecondBoard = 0;  // last sign of life from ESP2
bool secondBoardSilent = false;
bool versionChecked = false;

bool slowMode = false;
bool savedSlowMode = false;
int clawDirection = 0;
float clawAngle = 90;
float savedClawAngle = 90;
bool clawActive = false;  // no signal before the first command
unsigned long lastClawUpdate = 0;
unsigned long settingsChangedTime = 0;

bool cabLights = false;
bool auxLights = false;

// Counts quick presses of a button
struct TapCounter {
  int count;
  unsigned long firstPress;
};
TapCounter couplerLeftTaps = { 0, 0 };
TapCounter couplerRightTaps = { 0, 0 };

unsigned long wifiButtonsSince = 0;  // since when Share + Options are held, 0 otherwise
bool optionsUsedForWifi = false;     // Options then does not change slow mode

// The buttons of the previous message, to detect a new press
struct Buttons {
  bool l3, r3, options;
  uint8_t dpad;
};
Buttons previous = {};

enum BootPress { BOOT_NONE, BOOT_SHORT, BOOT_LONG };
unsigned long bootPressStart = 0;
bool bootReleased = false;  // a press only counts after a release
unsigned long lastStatusTime = 0;
unsigned long longestGap = 0;
unsigned long messageCount = 0;
int controllerBattery = 0;  // percent, from the last message
bool batteryWarned = false;
unsigned long batteryWarningTime = 0;
int rumblesLeft = 0;
unsigned long lastRumbleTime = 0;

// ---------- Log ----------

// To USB and Bluetooth. Never waits.
void logEvent(const char *format, ...) {
  char line[BLE_LOG_LINE];
  int start = snprintf(line, sizeof(line), "[%.1f] ", millis() / 1000.0);
  va_list arguments;
  va_start(arguments, format);
  vsnprintf(line + start, sizeof(line) - start, format, arguments);
  va_end(arguments);
  Serial.println(line);
  sendToBleLog(line);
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

String makeName() {
  uint64_t mac = ESP.getEfuseMac();  // the first byte of the address is the lowest one
  char ending[6];
  snprintf(ending, sizeof(ending), "-%02x%02x", (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  return String(EXCAVATOR_NAME) + ending;
}

// ---------- Motors ----------

void setMotor(const Motor &motor, int power) {
  int duty = constrain(abs(power), 0, 255) * PWM_FULL / 255;
  // Both inputs high brake the motor, both low let it freewheel
  int driven = duty, other = 0;
  if (motor.brakePwm && duty > 0) {
    driven = PWM_FULL;
    other = PWM_FULL - duty;
  }
  ledcWrite(motor.channel0, power > 0 ? driven : other);
  ledcWrite(motor.channel1, power < 0 ? driven : other);
}

void setupMotorPins() {
  for (const Motor *motor : motors) {
    pinMode(motor->pin0, OUTPUT);
    pinMode(motor->pin1, OUTPUT);
    digitalWrite(motor->pin0, LOW);
    digitalWrite(motor->pin1, LOW);
  }
}

void setupMotorPwm() {
  for (const Motor *motor : motors) {
    ledcSetup(motor->channel0, motor->frequency, PWM_BITS);
    ledcSetup(motor->channel1, motor->frequency, PWM_BITS);
    ledcAttachPin(motor->pin0, motor->channel0);
    ledcAttachPin(motor->pin1, motor->channel1);
  }
}

// To ESP2: right away when a power changes (every 20 ms at most), otherwise every 50 ms while
// moving and just after a stop, in case a stop order gets lost. After that every 2 s, to keep the
// USB log readable.
void sendMotorOrders(bool now) {
  const Motion &firstTrack = SWAP_TRACKS ? rightTrack : leftTrack;
  const Motion &secondTrack = SWAP_TRACKS ? leftTrack : rightTrack;
  int power[4] = { firstTrack.power, secondTrack.power, dipper.power, bucket.power };
  bool changed = memcmp(power, sentPower, sizeof(power)) != 0;
  bool moving = power[0] || power[1] || power[2] || power[3];
  // A stop is sent without waiting
  if (moving || changed) lastMovingOrder = millis();
  bool repeat = moving || millis() - lastMovingOrder < 500;
  unsigned long interval = changed ? (moving ? 20 : 0) : repeat ? 50 : 2000;
  if (!now && millis() - lastMotorFrame < interval) return;
  lastMotorFrame = millis();
  memcpy(sentPower, power, sizeof(power));
  char text[40];
  snprintf(text, sizeof(text), "M%d,%d,%d,%d", power[0], power[1], power[2], power[3]);
  sendFrame(text);
}

void writeMotors() {
  setMotor(boomMotor, boom.power);
  setMotor(turretMotor, turret.power);
  setMotor(thumbMotor, thumb.power);
  setMotor(clawMotor, clawRotation.power);
}

// Immediate stop, without a ramp
void stopAllMotors() {
  for (Motion *motion : motions) motion->target = motion->speed = motion->power = motion->kickLeft = 0;
  clawDirection = 0;
  wifiButtonsSince = 0;
  writeMotors();
  sendMotorOrders(true);
}

bool isMoving() {
  for (const Motion *motion : motions) {
    if (motion->target != 0 || motion->speed != 0) return true;
  }
  return clawDirection != 0;
}

// Raises the power for a moment at a start or a change of direction. Not when the movement only
// stopped for an instant: it still turns, and a stick held at the edge of its dead zone would
// give kick after kick.
int addKick(Motion &motion, int power, unsigned long elapsed) {
  if (motion.speed == 0) {
    motion.restMs = min(motion.restMs + (int)elapsed, 1000);
    motion.kickLeft = 0;
    return power;
  }
  int direction = motion.speed > 0 ? 1 : -1;
  if (direction != motion.lastDirection || motion.restMs >= 200) motion.kickLeft = motion.kickMs;
  else motion.kickLeft = max(motion.kickLeft - (int)elapsed, 0);
  motion.lastDirection = direction;
  motion.restMs = 0;
  return motion.kickLeft > 0 ? max(power, motion.kickPower) : power;
}

void updateMotion(Motion &motion, unsigned long elapsed) {
  // Slowing down or changing direction uses the faster stopping ramp
  bool braking = fabsf(motion.target) < fabsf(motion.speed) || motion.target * motion.speed < 0;
  float step = 255.0f * elapsed / (braking ? motion.brakeMs : motion.accelMs);
  if (motion.speed < motion.target) motion.speed = min(motion.speed + step, motion.target);
  else motion.speed = max(motion.speed - step, motion.target);

  int power = 0;
  if (motion.speed != 0) power = motion.minPower + lroundf(fabsf(motion.speed) * (motion.maxPower - motion.minPower) / 255);
  power = addKick(motion, power, elapsed);
  motion.power = (motion.speed < 0) != motion.reversed ? -power : power;
}

void updateMotions() {
  unsigned long now = millis();
  unsigned long elapsed = now - lastMotionUpdate;
  if (elapsed == 0) return;
  lastMotionUpdate = now;
  for (Motion *motion : motions) updateMotion(*motion, elapsed);
  writeMotors();
  sendMotorOrders(false);
}

// ---------- Servos ----------

void writeServo(Servo &servo, float angle) {
  servo.writeMicroseconds(lroundf(SERVO_PULSE_0 + angle * (SERVO_PULSE_180 - SERVO_PULSE_0) / 180));
}

// Both servos share a timer: they are set up together, before any signal. With 16 bits their
// steps are too small to see; the default would be almost 2 degrees.
void setupServos() {
  couplerServo.attach(couplerServoPin);
  clawServo.attach(clawServoPin);
  couplerServo.setTimerWidth(16);
  clawServo.setTimerWidth(16);
}

void moveCoupler(int position, const char *side) {
  writeServo(couplerServo, position);
  logEvent("Attache rapide : position %s (%d degres)", side, position);
}

void updateClaw() {
  unsigned long now = millis();
  unsigned long elapsed = min(now - lastClawUpdate, 50UL);
  if (elapsed == 0) return;
  lastClawUpdate = now;
  if (clawDirection == 0) return;
  float before = clawAngle;
  clawAngle = constrain(clawAngle + clawDirection * CLAW_SPEED * elapsed / 1000, CLAW_MIN, CLAW_MAX);
  if (clawAngle == before && clawActive) return;
  clawActive = true;
  settingsChangedTime = now;
  writeServo(clawServo, clawAngle);
}

// ---------- Small helpers ----------

// Returns true on the third press within the given time
bool tripleTap(TapCounter &taps, unsigned long windowMs) {
  unsigned long now = millis();
  if (taps.count == 0 || now - taps.firstPress > windowMs) {
    taps.count = 0;
    taps.firstPress = now;
  }
  taps.count++;
  if (taps.count < 3) return false;
  taps.count = 0;
  return true;
}

void rumbleNow() {
  if (controller) controller->playDualRumble(0, 150, 0x80, 0x80);
}

// One after the other, otherwise the controller would merge them into one long rumble
void rumble(int times) {
  rumblesLeft = times;
}

void updateRumble() {
  if (!controller) rumblesLeft = 0;
  if (rumblesLeft == 0 || millis() - lastRumbleTime < 350) return;
  lastRumbleTime = millis();
  rumblesLeft--;
  rumbleNow();
}

void updateLights() {
  digitalWrite(cabLightsPin, cabLights);
  digitalWrite(auxLightsPin, auxLights);
}

// Saves when everything stands still and nothing changed for 2 s
void saveSettings() {
  if (slowMode != savedSlowMode) settings.putBool("slow", savedSlowMode = slowMode);
  if (clawAngle != savedClawAngle) settings.putFloat("claw", savedClawAngle = clawAngle);
}

void updateSettingsStorage() {
  if (!isMoving() && millis() - settingsChangedTime > 2000) saveSettings();
}

void restartInWifiMode() {
  stopAllMotors();
  rumbleNow();
  logEvent("Mode WiFi, commandes coupees. Ce log s'arrete ici");
  couplerServo.release();
  clawServo.release();
  saveSettings();
  settings.putBool("wifi", true);
  delay(300);  // lets the Bluetooth log go out
  if (controller) controller->disconnect();
  delay(200);
  ESP.restart();
}

// ---------- Controller ----------

void onConnectedController(ControllerPtr ctl) {
  if (controller != nullptr) {
    logEvent("Une manette est deja connectee, la deuxieme est ignoree");
    ctl->disconnect();
    return;
  }
  logEvent("Manette connectee : %s", ctl->getModelName().c_str());
  controller = ctl;
  BP32.enableNewBluetoothConnections(false);  // searching takes radio time
  previous = {};
  batteryWarned = false;
  lastInputTime = millis();
}

void onDisconnectedController(ControllerPtr ctl) {
  if (controller != ctl) return;
  logEvent("Manette deconnectee, dernier message il y a %lu ms, batterie %d%%", millis() - lastInputTime, controllerBattery);
  controller = nullptr;
  waitForNeutral = true;
  stopAllMotors();
  BP32.enableNewBluetoothConnections(true);
}

// Current top speed
float topSpeed() {
  return slowMode ? 255.0f * SLOW_MODE_PERCENT / 100 : 255.0f;
}

// The edge of the dead zone gives 0, full stick gives top speed
float stickSpeed(int axis, float curve = 1) {
  float amount = constrain((abs(axis) - STICK_DEADZONE) / (511.0f - STICK_DEADZONE), 0.0f, 1.0f);
  if (curve != 1) amount = powf(amount, curve);
  return (axis < 0 ? -amount : amount) * topSpeed();
}

// Upper button: forward, full speed with a soft start. Trigger: backward, by pressure.
float trackSpeed(bool forward, int trigger) {
  if (forward) return topSpeed();
  float amount = constrain((trigger - TRIGGER_DEADZONE) / (1000.0f - TRIGGER_DEADZONE), 0.0f, 1.0f);
  return -amount * topSpeed();
}

float buttonSpeed(bool plus, bool minus) {
  return plus == minus ? 0 : plus ? topSpeed() : -topSpeed();
}

void processWifiButtons(bool share, bool options) {
  if (!share || !options) {
    wifiButtonsSince = 0;
    return;
  }
  optionsUsedForWifi = true;
  if (wifiButtonsSince == 0) wifiButtonsSince = millis();
  if (millis() - wifiButtonsSince >= WIFI_BUTTONS_MS) restartInWifiMode();
}

void processGamepad(ControllerPtr ctl) {
  leftTrack.target = trackSpeed(ctl->l1(), ctl->brake());
  rightTrack.target = trackSpeed(ctl->r1(), ctl->throttle());
  turret.target = stickSpeed(ctl->axisX(), TURRET_CURVE);
  dipper.target = stickSpeed(ctl->axisY());
  boom.target = stickSpeed(ctl->axisRY());
  bucket.target = stickSpeed(ctl->axisRX());
  thumb.target = buttonSpeed(ctl->dpad() & DPAD_DOWN, ctl->dpad() & DPAD_UP);
  clawRotation.target = buttonSpeed(ctl->b(), ctl->x());   // circle, square
  clawDirection = (int)ctl->y() - (int)ctl->a();           // triangle, cross

  Buttons now = { ctl->thumbL(), ctl->thumbR(), ctl->miscStart(), ctl->dpad() };

  uint8_t pressed = now.dpad & ~previous.dpad;
  if ((pressed & DPAD_LEFT) && tripleTap(couplerLeftTaps, 800)) moveCoupler(COUPLER_LEFT, "gauche");
  if ((pressed & DPAD_RIGHT) && tripleTap(couplerRightTaps, 800)) moveCoupler(COUPLER_RIGHT, "droite");

  if (now.r3 && !previous.r3) {
    cabLights = !cabLights;
    logEvent("Phares de cabine %s", cabLights ? "allumes" : "eteints");
  }
  if (now.l3 && !previous.l3) {
    auxLights = !auxLights;
    logEvent("Deuxieme lumiere %s", auxLights ? "allumee" : "eteinte");
  }

  processWifiButtons(ctl->miscSelect(), now.options);
  // When Options is released, because it can also be the start of Share + Options
  if (now.options && !previous.options && !ctl->miscSelect()) optionsUsedForWifi = false;
  if (!now.options && previous.options && !optionsUsedForWifi) {
    slowMode = !slowMode;
    settingsChangedTime = millis();
    rumble(slowMode ? 1 : 2);
    logEvent("Mode lent %s", slowMode ? "active" : "coupe");
  }

  previous = now;
}

// ---------- ESP2 ----------

void processSecondBoard() {
  char text[LINK_FRAME_MAX];
  while (readFrame(text, sizeof(text))) {
    if (secondBoardSilent) logEvent("ESP2 repond de nouveau");
    secondBoardSilent = false;
    lastSecondBoard = millis();
    if (text[0] == 'L') logEvent("ESP2 : %s", text + 1);
    if (text[0] == 'S' && !versionChecked) {
      versionChecked = true;
      bool same = strcmp(text + 1, EXCAVATOR_VERSION) == 0;
      logEvent("ESP2 present, programme %s%s", text + 1, same ? "" : ". ATTENTION, version differente d'ESP1");
    }
  }
  if (!secondBoardSilent && millis() - lastSecondBoard > 5000) {
    secondBoardSilent = true;
    versionChecked = false;
    logEvent("ESP2 ne repond pas : chenilles, balancier et godet peut-etre arretes");
  }
}

// ---------- Continuous tasks ----------

BootPress readBootButton() {
  bool pressed = digitalRead(bootButtonPin) == LOW;
  if (!pressed) {
    bool shortPress = bootPressStart != 0 && millis() - bootPressStart >= 50;
    bootReleased = true;
    bootPressStart = 0;
    return shortPress ? BOOT_SHORT : BOOT_NONE;
  }
  if (!bootReleased) return BOOT_NONE;
  if (bootPressStart == 0) bootPressStart = millis();
  if (millis() - bootPressStart < 5000) return BOOT_NONE;
  bootReleased = false;
  bootPressStart = 0;
  return BOOT_LONG;
}

void updateBootButton() {
  BootPress press = readBootButton();
  if (press == BOOT_SHORT) restartInWifiMode();
  if (press == BOOT_LONG) {
    stopAllMotors();
    logEvent("Manettes appairees oubliees");
    BP32.forgetBluetoothKeys();
    delay(1000);
    // Holding BOOT during a restart could start the ESP32 in USB upload mode
    while (digitalRead(bootButtonPin) == LOW) {
      lastLoopTime = millis();
      esp_task_wdt_reset();
      delay(10);
    }
    ESP.restart();
  }
}

void updateBatteryWarning() {
  // 0 means that the controller has not reported its battery yet
  if (!controller || signalLost || controller->battery() == 0 || controllerBattery > LOW_BATTERY_PERCENT) return;
  if (batteryWarned && millis() - batteryWarningTime < BATTERY_WARNING_MINUTES * 60000) return;
  batteryWarned = true;
  batteryWarningTime = millis();
  rumble(3);
  logEvent("Batterie de la manette faible (%d%%), la recharger", controllerBattery);
}

// Every 2 s while moving, 10 s when idle, one minute without a controller
void updateStatusLog() {
  unsigned long interval = !controller ? 60000 : isMoving() ? 2000 : 10000;
  if (millis() - lastStatusTime < interval) return;
  unsigned long perSecond = messageCount * 1000 / (millis() - lastStatusTime);
  lastStatusTime = millis();
  messageCount = 0;
  if (!controller) {
    logEvent("Pas de manette, memoire %u", ESP.getFreeHeap());
    return;
  }
  logEvent("chenilles %d/%d tourelle %d fleche %d balancier %d godet %d pouce %d pince %d/%d",
           leftTrack.power, rightTrack.power, turret.power, boom.power, dipper.power, bucket.power,
           thumb.power, clawRotation.power, (int)clawAngle);
  logEvent("ecart %lu ms, %lu msg/s, batterie %d%%, memoire %u%s", longestGap, perSecond, controllerBattery,
           ESP.getFreeHeap(), slowMode ? ", mode lent" : "");
  longestGap = 0;
}

// ---------- WiFi mode ----------

// The LED of the ESP32 is on GPIO 2, which is also one of the two inputs of the thumb motor. Both
// inputs get the same level here: that brakes the motor and can never turn it.
void setOnboardLed(bool on) {
  digitalWrite(thumbMotor.pin0, on);
  digitalWrite(thumbMotor.pin1, on);
}

// Called by a timer, to keep blinking while the WiFi code is busy
void updateWifiLights() {
  unsigned long now = millis();
  bool led = false;
  switch (wifiState) {
    case WIFI_CONNECTING: led = (now / 250) % 2; break;
    case WIFI_SETUP_PAGE: led = now % 1500 < 150 || (now % 1500 >= 300 && now % 1500 < 450); break;
    case WIFI_READY: led = now % 2000 < 150; break;
    case WIFI_UPLOADING: led = (now / 60) % 2; break;
  }
  bool first = led;
  bool second = led;
  if (wifiState == WIFI_SETUP_PAGE) {
    first = (now / 500) % 2;
    second = !first;
  }
  digitalWrite(cabLightsPin, first);
  digitalWrite(auxLightsPin, second);
  setOnboardLed(led);
}

void connectWifi() {
  logEvent("Connexion au WiFi");
  wifiState = WIFI_CONNECTING;
  wifiConnectStart = millis();
  WiFi.begin();  // the network saved by the setup page
}

void openSetupPage() {
  logEvent("Configuration du WiFi, rejoindre le reseau %s", excavatorName.c_str());
  ArduinoOTA.end();
  WiFi.disconnect();
  wifiState = WIFI_SETUP_PAGE;
  wifiModeStart = millis();
  wifiManager.startConfigPortal(excavatorName.c_str());
}

void wifiReady() {
  logEvent("WiFi connecte, adresse %s, signal %d dBm. Pret pour un envoi", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  wifiState = WIFI_READY;
  wifiModeStart = millis();
  wifiWasConnected = true;
  ArduinoOTA.begin();
}

void leaveWifiMode(const char *reason) {
  logEvent("%s, retour a la conduite", reason);
  delay(100);
  ESP.restart();
}

// Only a controller that is already paired can connect here, with PS
void onControllerInWifiMode(ControllerPtr ctl) {
  ctl->disconnect();
  // Just after startup, this can be the controller that is not off yet
  if (millis() < 5000) return;
  leaveWifiMode("PS appuye");
}

void setupUploads() {
  ArduinoOTA.setHostname(excavatorName.c_str());
  ArduinoOTA.setPassword(UPDATE_PASSWORD);
  ArduinoOTA.setTimeout(UPLOAD_TIMEOUT_MS);
  ArduinoOTA.onStart([]() {
    wifiState = WIFI_UPLOADING;
    logEvent("Envoi commence");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    logEvent("Envoi echoue, erreur %u. Vous pouvez recommencer", error);
    wifiState = WIFI_READY;
    wifiModeStart = millis();
  });
}

void setupPortal() {
  wifiManager.setDebugOutput(false);  // otherwise the WiFi settings show up on USB
  wifiManager.setHostname(excavatorName.c_str());
  wifiManager.setTitle("Excavateur RC");
  wifiManager.setConnectTimeout(WIFI_CONNECT_TIMEOUT_MS / 1000);
  wifiManager.setConfigPortalBlocking(false);
  std::vector<const char *> menu = { "wifi", "info", "exit" };
  wifiManager.setMenu(menu);

  // WiFiManager has its own update page, without a password. The setup network is open, so that
  // page is blocked: uploads go through ArduinoOTA and UPDATE_PASSWORD.
  wifiManager.setWebServerCallback([]() {
    auto blocked = []() {
      wifiManager.server->send(403, "text/plain", "Envoyer le programme avec l'IDE Arduino");
    };
    wifiManager.server->on("/update", blocked);
    wifiManager.server->on("/u", blocked);
  });
}

void startWifiMode() {
  logEvent("Excavateur %s, mode WiFi, commandes coupees", EXCAVATOR_VERSION);
  wifiLights.attach_ms(20, updateWifiLights);
  BP32.setup(&onControllerInWifiMode, [](ControllerPtr) {});
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(false);
  WiFi.setHostname(excavatorName.c_str());
  WiFi.mode(WIFI_STA);
  setupUploads();
  setupPortal();
  wifiModeStart = millis();
  if (wifiManager.getWiFiIsSaved()) connectWifi();
  else openSetupPage();
}

void loopWifiMode() {
  BP32.update();
  processSecondBoard();
  BootPress press = readBootButton();
  if (press == BOOT_SHORT) leaveWifiMode("BOOT appuye");
  if (press == BOOT_LONG && wifiState != WIFI_SETUP_PAGE) openSetupPage();
  if (millis() - wifiModeStart > WIFI_MODE_MINUTES * 60000) leaveWifiMode("Temps du mode WiFi ecoule");

  bool connected = WiFi.status() == WL_CONNECTED;
  switch (wifiState) {
    case WIFI_CONNECTING:
      if (connected) {
        wifiReady();
      } else if (millis() - wifiConnectStart > WIFI_CONNECT_TIMEOUT_MS) {
        // After a lost connection, try again: the network itself is fine
        if (wifiWasConnected) connectWifi();
        else openSetupPage();
      }
      break;
    case WIFI_SETUP_PAGE:
      wifiManager.process();
      if (wifiManager.getConfigPortalActive()) break;
      if (WiFi.status() == WL_CONNECTED) wifiReady();
      else leaveWifiMode("Page de configuration fermee");
      break;
    case WIFI_READY:
      if (connected) {
        // Repeated, because ESP2 restarts after each upload
        if (millis() - lastWifiFrame > 5000) {
          lastWifiFrame = millis();
          sendWifiFrame(WiFi.SSID(), WiFi.psk(), excavatorName + "-2", UPDATE_PASSWORD);
        }
        ArduinoOTA.handle();  // stays here during an upload, then restarts
      } else {
        ArduinoOTA.end();
        connectWifi();
      }
      break;
    case WIFI_UPLOADING: break;
  }
  delay(2);
}

// ---------- Protection ----------

bool controlsReleased(ControllerPtr ctl) {
  int sticks = max(max(abs(ctl->axisX()), abs(ctl->axisY())), max(abs(ctl->axisRX()), abs(ctl->axisRY())));
  if (sticks > STICK_DEADZONE || ctl->brake() > TRIGGER_DEADZONE || ctl->throttle() > TRIGGER_DEADZONE) return false;
  if (ctl->l1() || ctl->r1() || ctl->dpad()) return false;
  return !ctl->a() && !ctl->b() && !ctl->x() && !ctl->y();
}

// Counts the messages of each LINK_CHECK_MS. Too few: motors stopped until the signal is back
void updateLinkCheck() {
  if (!controller) {
    linkWeak = waitForNeutral = true;
    linkMessages = 0;
    linkCheckStart = millis();
    return;
  }
  unsigned long elapsed = millis() - linkCheckStart;
  if (elapsed < LINK_CHECK_MS) return;
  int perSecond = linkMessages * 1000 / elapsed;
  linkMessages = 0;
  linkCheckStart = millis();

  bool weak = perSecond < MIN_MESSAGES_PER_SECOND;
  if (weak == linkWeak) return;
  linkWeak = weak;
  if (weak) {
    waitForNeutral = true;
    stopAllMotors();
    logEvent("Signal faible, moteurs arretes (%d msg/s)", perSecond);
  } else {
    logEvent("Bon signal (%d msg/s)%s", perSecond, controlsReleased(controller) ? "" : ", relacher d'abord les sticks et boutons");
  }
}

// Called by a timer that keeps running when loop() hangs. Without it, the motors would keep
// their last speed. ESP2 stops by itself when no orders arrive.
void stopIfFrozen() {
  unsigned long last = lastLoopTime;  // read first, loop() can change it at any moment
  if (millis() - last < FREEZE_STOP_MS) return;
  wasFrozen = true;
  for (const Motor *motor : motors) setMotor(*motor, 0);
}

// Called from loop(), because the restart watches the task that calls it
void startFreezeProtection() {
  freezeProtection = true;
  lastLoopTime = millis();
  freezeCheck.attach_ms(50, stopIfFrozen);
  esp_task_wdt_init(FREEZE_RESTART_SECONDS, true);
  esp_task_wdt_add(nullptr);
}

// ---------- Setup and loop ----------

void setup() {
  setupMotorPins();  // first, so that nothing moves at startup
  pinMode(cabLightsPin, OUTPUT);
  pinMode(auxLightsPin, OUTPUT);
  pinMode(bootButtonPin, INPUT_PULLUP);
  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(1024);  // so that the log never holds up the motors
  Serial.begin(115200);

  excavatorName = makeName();
  settings.begin("excavator", false);
  wifiMode = settings.getBool("wifi", false);
  if (wifiMode) {
    settings.putBool("wifi", false);  // the next startup is a normal one
    startWifiMode();
    return;
  }

  bleLogQueue = xQueueCreate(40, BLE_LOG_LINE);
  logEvent("Excavateur %s, compile %s %s, cause du demarrage : %s", EXCAVATOR_VERSION, __DATE__, __TIME__, resetReason());
  logEvent("Nom WiFi et Bluetooth : %s", excavatorName.c_str());
  if (strcmp(UPDATE_PASSWORD, "change-me") == 0) logEvent("ATTENTION : pas de Secrets.h, mot de passe WiFi par defaut");

  slowMode = savedSlowMode = settings.getBool("slow", false);
  clawAngle = savedClawAngle = constrain(settings.getFloat("claw", 90), CLAW_MIN, CLAW_MAX);
  if (slowMode) logEvent("Mode lent active");
  setupMotorPwm();
  setupServos();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);
  BP32.enableNewBluetoothConnections(true);
  // Strongest Bluetooth signal. A controller that can't hear the replies repeats its messages.
  if (esp_bredr_tx_power_set(ESP_PWR_LVL_P9, ESP_PWR_LVL_P9) != ESP_OK) logEvent("Puissance Bluetooth inchangee");
  startBleLog(excavatorName);

  lastMotionUpdate = lastClawUpdate = lastSecondBoard = millis();
}

void loop() {
  if (wifiMode) {
    loopWifiMode();
    return;
  }

  if (!freezeProtection) startFreezeProtection();
  lastLoopTime = millis();
  esp_task_wdt_reset();
  if (wasFrozen) {
    wasFrozen = false;
    waitForNeutral = true;
    stopAllMotors();
    logEvent("Programme bloque un moment, moteurs arretes");
  }

  BP32.update();
  if (controller && controller->isConnected() && controller->hasData() && controller->isGamepad()) {
    longestGap = max(longestGap, millis() - lastInputTime);
    lastInputTime = millis();
    controllerBattery = min(controller->battery() * 2 / 5, 100);  // a PS4 controller sends 1 to 251
    messageCount++;
    linkMessages++;
    signalLost = false;
    if (!linkWeak && controlsReleased(controller)) waitForNeutral = false;
    if (!waitForNeutral) processGamepad(controller);
  }

  if (!signalLost && (!controller || millis() - lastInputTime > SIGNAL_TIMEOUT_MS)) {
    logEvent("Signal perdu, moteurs arretes");
    signalLost = true;
    waitForNeutral = true;
    stopAllMotors();
  }

  updateLinkCheck();
  updateMotions();
  updateClaw();
  updateLights();
  processSecondBoard();
  updateSettingsStorage();
  updateBootButton();
  updateBatteryWarning();
  updateRumble();
  updateStatusLog();
  delay(1);
}
