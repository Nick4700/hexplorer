#pragma once
#include <stdint.h>
#include "Arduino.h"
#define WL_CONNECTED 3
enum WiFiMode_t { WIFI_STA = 1 };
struct IPAddress { uint32_t v; };
struct WiFiClass {
  void mode(WiFiMode_t);
  void setSleep(bool);
  void begin(const char* ssid, const char* pass);
  int status();
  bool reconnect();
};
extern WiFiClass WiFi;
