#include "esp32/udp_link.h"

#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#if __has_include("secrets.h")
#include "secrets.h"      // #define WIFI_SSID "..." / WIFI_PASS "..."  (not in git)
#endif
#ifndef WIFI_SSID
#define WIFI_SSID "hexplorer-hotspot"     // 2.4 GHz hotspot of the laptop (manual 10)
#define WIFI_PASS "change-me"
#endif

namespace {
struct NetCtx { HexComms* comms; HexController* ctrl; };

void netTask(void* arg) {
  NetCtx* c = (NetCtx*)arg;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                      // modem sleep adds tens of ms of jitter to the command link
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  MDNS.begin("hexplorer");
  WiFiUDP udp;
  udp.begin(HEX_PORT_COMMAND);
  IPAddress bridge;                          // the sender of the last valid command
  bool have_bridge = false;
  uint32_t seq = 0, next_tx = millis(), next_wifi_check = millis() + 5000;
  uint8_t buf[256];
  for (;;) {
    for (int n = udp.parsePacket(); n > 0; n = udp.parsePacket()) {
      const int len = udp.read(buf, sizeof buf);
      if (c->comms->onPacket(buf, len > 0 ? (size_t)len : 0, millis()) == HexRx::OK) {
        bridge = udp.remoteIP();
        have_bridge = true;
      }
    }
    const uint32_t now = millis();
    if ((int32_t)(now - next_tx) >= 0) {
      next_tx += 20;
      HexTelemetry t;
      if (have_bridge && WiFi.status() == WL_CONNECTED && c->ctrl->telemetry(t)) {
        t.hdr.seq = seq++;
        udp.beginPacket(bridge, HEX_PORT_TELEMETRY);
        udp.write((const uint8_t*)&t, sizeof t);
        udp.endPacket();
      }
    }
    if ((int32_t)(now - next_wifi_check) >= 0) {
      next_wifi_check = now + 5000;
      if (WiFi.status() != WL_CONNECTED) WiFi.reconnect();   // the control loop does not care; it stops on its own
    }
    vTaskDelay(1);
  }
}
NetCtx ctx;
}  // namespace

void startNetwork(HexComms& comms, HexController& ctrl) {
  ctx = {&comms, &ctrl};
  xTaskCreatePinnedToCore(netTask, "net", 8192, &ctx, 1, nullptr, 0);   // core 0; the control task runs on core 1
}
