#pragma once
#include "WiFi.h"
class WiFiUDP {
 public:
  uint8_t begin(uint16_t port);
  int parsePacket();
  int read(uint8_t* buf, size_t len);
  IPAddress remoteIP();
  int beginPacket(IPAddress ip, uint16_t port);
  size_t write(const uint8_t* buf, size_t len);
  int endPacket();
};
