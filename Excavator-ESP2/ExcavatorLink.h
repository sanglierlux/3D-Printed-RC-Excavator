// Serial link between the two ESP32s of the excavator.
//
// THE SAME FILE, identical, is in both folders: Excavator and Excavator-ESP2.
//
// The TX wire of each ESP32 is also used by its USB port. So log text travels on the same line as
// the orders. A frame starts with ~ and ends with a checksum (CRC): anything else, text or noise,
// is ignored.
//
//   ~M<RT-MTR>,<LT-MTR>,<dipper>,<bucket>*CRC   ESP1 to ESP2: powers from -255 to 255
//   ~W<random>,<encrypted data>*CRC             ESP1 to ESP2: go to WiFi mode
//   ~S<version>*CRC                             ESP2 to ESP1: I am here, every second
//   ~L<text>*CRC                                ESP2 to ESP1: message for the log
#pragma once

#include <Arduino.h>
#include <MD5Builder.h>

const char *const EXCAVATOR_VERSION = "V2";  // the same in both programs

const int LINK_FRAME_MAX = 420;

static uint16_t linkCrc(const char *text) {
  uint16_t crc = 0xFFFF;
  while (*text) {
    crc ^= (uint16_t)(uint8_t)*text++ << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

// Written in one go, so that log text can't cut the frame
static void sendFrame(const char *text) {
  char line[LINK_FRAME_MAX + 10];
  int length = snprintf(line, sizeof(line), "~%s*%04X\r\n", text, linkCrc(text));
  if (length < (int)sizeof(line)) Serial.write((const uint8_t *)line, length);
}

// Never waits. Returns true when a complete and correct frame is in text.
static bool readFrame(char *text, size_t size) {
  static char buffer[LINK_FRAME_MAX + 6];
  static size_t length = 0;
  static bool inFrame = false;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '~') {
      inFrame = true;
      length = 0;
    } else if (inFrame && (c == '\r' || c == '\n')) {
      inFrame = false;
      if (length < 6 || buffer[length - 5] != '*') continue;
      buffer[length] = 0;
      char *end;
      unsigned long crc = strtoul(buffer + length - 4, &end, 16);
      if (end != buffer + length) continue;
      buffer[length - 5] = 0;
      if (crc != linkCrc(buffer) || length - 4 > size) continue;
      strcpy(text, buffer);
      return true;
    } else if (inFrame) {
      if (length < sizeof(buffer) - 1) buffer[length++] = c;
      else inFrame = false;
    }
  }
  return false;
}

// The WiFi password goes from ESP1 to ESP2 over a line that is visible on USB. So it is masked
// with UPDATE_PASSWORD, to keep it from ending up readable in a log copied somewhere.
static void linkMask(uint8_t *data, size_t length, const char *password, const String &nonce) {
  uint8_t key[16];
  for (size_t i = 0; i < length; i++) {
    if (i % 16 == 0) {
      MD5Builder md5;
      md5.begin();
      md5.add(String(password) + ":" + nonce + ":" + String((unsigned int)(i / 16)));
      md5.calculate();
      md5.getBytes(key);
    }
    data[i] ^= key[i % 16];
  }
}

static void sendWifiFrame(const String &ssid, const String &wifiPassword, const String &name, const char *password) {
  String plain = ssid + "\n" + wifiPassword + "\n" + name;
  char check[5];
  snprintf(check, sizeof(check), "%04X", linkCrc(plain.c_str()));
  plain = String(check) + plain;
  char nonce[9];
  snprintf(nonce, sizeof(nonce), "%08X", (unsigned int)esp_random());

  uint8_t data[200];
  size_t length = plain.length();
  if (length > sizeof(data)) return;
  memcpy(data, plain.c_str(), length);
  linkMask(data, length, password, nonce);

  char text[LINK_FRAME_MAX];
  int position = snprintf(text, sizeof(text), "W%s,", nonce);
  for (size_t i = 0; i < length; i++) position += snprintf(text + position, sizeof(text) - position, "%02X", data[i]);
  sendFrame(text);
}

// Returns false when the two programs don't have the same UPDATE_PASSWORD
static bool readWifiFrame(const char *text, const char *password, String &ssid, String &wifiPassword, String &name) {
  size_t textLength = strlen(text);
  if (textLength < 20 || text[9] != ',') return false;
  String nonce = String(text).substring(1, 9);
  uint8_t data[201];
  size_t length = (textLength - 10) / 2;
  if (length >= sizeof(data)) return false;
  for (size_t i = 0; i < length; i++) {
    char pair[3] = { text[10 + 2 * i], text[11 + 2 * i], 0 };
    data[i] = strtoul(pair, nullptr, 16);
  }
  linkMask(data, length, password, nonce);
  data[length] = 0;

  String plain = String((const char *)data);
  if (plain.length() != length) return false;
  char check[5];
  snprintf(check, sizeof(check), "%04X", linkCrc(plain.c_str() + 4));
  if (plain.substring(0, 4) != check) return false;
  int first = plain.indexOf('\n');
  int second = plain.indexOf('\n', first + 1);
  if (first < 0 || second < 0) return false;
  ssid = plain.substring(4, first);
  wifiPassword = plain.substring(first + 1, second);
  name = plain.substring(second + 1);
  return true;
}
