// M3 bench: ESP32-CAM (AI-Thinker board, OV2640) as a Wi-Fi snapshot camera.
// The laptop asks  http://<camera ip>/capture  and gets one 320 x 240 JPEG (the size M3's goal-marker config expects).
// The ArUco marker is found on the laptop (mega_bench.py --cam, or cam_marker.py), never on the camera.
// The camera is NOT wired to the Mega: it only shares 5 V and GND.
//
// Power: the camera draws short peaks of 300-400 mA. Use a separate 5 V supply (or a good USB charger), common GND with the
//        Mega. The Mega's 5 V pin from USB is often too weak and the camera resets ("Brownout detector").
// Upload: AI-Thinker boards have no USB chip. Use an FTDI/USB-serial adapter: adapter TX -> U0R, RX -> U0T, GND -> GND,
//         5 V -> 5V, and a jumper IO0 -> GND while uploading (remove it and press reset to run). Board: "AI Thinker ESP32-CAM".
//         Arduino IDE: ESP32 board package (Espressif). No extra library.
// Fill in WIFI_SSID / WIFI_PASSWORD, upload, open the Serial Monitor (115200): it prints the IP address.
// Test in a browser: http://<ip>/capture
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

static const char* WIFI_SSID = "YOUR_WIFI";
static const char* WIFI_PASSWORD = "YOUR_PASSWORD";

// AI-Thinker ESP32-CAM pin map
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

WebServer server(80);

static bool start_camera() {
    camera_config_t c = {};
    c.ledc_channel = LEDC_CHANNEL_0;
    c.ledc_timer = LEDC_TIMER_0;
    c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
    c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
    c.pin_xclk = XCLK_GPIO_NUM;  c.pin_pclk = PCLK_GPIO_NUM;  c.pin_vsync = VSYNC_GPIO_NUM;  c.pin_href = HREF_GPIO_NUM;
    c.pin_sccb_sda = SIOD_GPIO_NUM;  c.pin_sccb_scl = SIOC_GPIO_NUM;
    c.pin_pwdn = PWDN_GPIO_NUM;  c.pin_reset = RESET_GPIO_NUM;
    c.xclk_freq_hz = 20000000;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size = FRAMESIZE_QVGA;            // 320 x 240: must match goal_marker.image_size_px in config/perception.yaml
    c.jpeg_quality = 12;
    c.fb_count = 1;
    c.grab_mode = CAMERA_GRAB_LATEST;
    return esp_camera_init(&c) == ESP_OK;
}

static void handle_capture() {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
        server.send(503, "text/plain", "camera capture failed");
        return;
    }
    server.sendHeader("Cache-Control", "no-store");
    server.setContentLength(fb->len);
    server.send(200, "image/jpeg", "");
    server.sendContent((const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
}

void setup() {
    Serial.begin(115200);
    if (!start_camera()) {
        Serial.println("# ERROR: camera did not start (power? ribbon cable?)");
        for (;;) delay(1000);
    }
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("# connecting to Wi-Fi");
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.print("\n# camera ready: http://");
    Serial.print(WiFi.localIP());
    Serial.println("/capture");
    server.on("/capture", HTTP_GET, handle_capture);
    server.begin();
}

void loop() {
    server.handleClient();
}
