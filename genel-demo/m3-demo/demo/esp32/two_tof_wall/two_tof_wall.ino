// M3 demo 3: duvar mesafesi ve acisi. Iki VL53L0X, aralari bilinen bir mesafe, ayni duvara bakar.
// ESP32 yalnizca iki mesafeyi yazar; duvar mesafesi ve acisi bilgisayarda hesaplanir (two_tof_wall.py),
// cunku M3'un hesabi bilgisayardadir (laptop/perception/terrain.py).
//
// Baglanti (ESP32 DevKit), iki sensor ayni I2C hattinda:
//   Ikisinin VCC -> 3V3, GND -> GND, SDA -> GPIO21, SCL -> GPIO22.
//   Sensor "on"  XSHUT -> GPIO25,  sensor "arka" XSHUT -> GPIO26.   (XSHUT, adresleri ayirmak icin gerekir.)
// "on" sensor = govdenin +x (ileri) tarafindaki, "arka" = -x tarafindaki. Ikisi de ayni yone (duvara) bakar.
//
// Kutuphane: Arduino IDE -> Library Manager -> "VL53L0X" (Pololu). Seri Cizici hizi 115200.
//
// Cikti satiri (Seri Cizici bunu cizer, two_tof_wall.py bunu okur):
//     front_mm:304,rear_mm:296
// 0 = okuma yok / zaman asimi; 1200 ve ustu = menzil disi. Bunlari bilgisayar gecersiz sayar.
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

static const uint8_t XSHUT_FRONT = 25;
static const uint8_t XSHUT_REAR = 26;
static const uint8_t ADDR_FRONT = 0x30;
static const uint8_t ADDR_REAR = 0x31;

VL53L0X front_sensor;
VL53L0X rear_sensor;

static void fail(const char* msg) {
    for (;;) {
        Serial.print("# HATA: ");
        Serial.println(msg);
        delay(1000);
    }
}

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);
    pinMode(XSHUT_FRONT, OUTPUT);
    pinMode(XSHUT_REAR, OUTPUT);
    digitalWrite(XSHUT_FRONT, LOW);   // ikisini kapat
    digitalWrite(XSHUT_REAR, LOW);
    delay(10);

    digitalWrite(XSHUT_FRONT, HIGH);  // once on sensoru ac, adresini degistir
    delay(10);
    front_sensor.setTimeout(500);
    if (!front_sensor.init()) fail("on sensor baslamadi");
    front_sensor.setAddress(ADDR_FRONT);

    digitalWrite(XSHUT_REAR, HIGH);   // sonra arka sensoru ac
    delay(10);
    rear_sensor.setTimeout(500);
    if (!rear_sensor.init()) fail("arka sensor baslamadi");
    rear_sensor.setAddress(ADDR_REAR);

    front_sensor.startContinuous(50);   // ~20 Hz
    rear_sensor.startContinuous(50);
    Serial.println("# two_tof_wall hazir");
}

static uint16_t read_mm(VL53L0X& s) {
    uint16_t d = s.readRangeContinuousMillimeters();
    return s.timeoutOccurred() ? 0 : d;
}

void loop() {
    uint16_t f = read_mm(front_sensor);
    uint16_t r = read_mm(rear_sensor);
    Serial.printf("front_mm:%u,rear_mm:%u\n", f, r);
}
