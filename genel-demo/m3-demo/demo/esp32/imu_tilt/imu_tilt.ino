// M3 demo 1: egim ve ters donme. MPU6050 -> ESP32 -> Seri Cizici (Serial Plotter).
//
// Baglanti (ESP32 DevKit):  MPU6050 VCC -> 3V3, GND -> GND, SDA -> GPIO21, SCL -> GPIO22.  AD0 -> GND (adres 0x68).
// Kart duz dururken cip yukari, X ileri, Y sol, Z yukari olmali.
// Arduino IDE: Kart "ESP32 Dev Module", Seri Cizici hizi 115200. Ek kutuphane GEREKMEZ (yalnizca Wire).
//
// Aciklar derece cinsinden. pitch + = ileri eksen (X) asagi, roll + = sag taraf asagi (M3/M5 sozlesmesi).
// "flipped" cizgisi: ters donunce 100, degilse 0 (cizicide gorunsun diye). Esik: ~120 derece giris, ~100 cikis (orientation.h).
//
// Ilk 2 saniye karti DURGUN tut: jiroskop sifir noktasi olculur.
#include <Arduino.h>
#include <Wire.h>
#include "orientation.h"
#include "mpu6050_si.h"

static const uint8_t MPU_ADDR = 0x68;
static const uint32_t PERIOD_US = 10000;   // 100 Hz
static const int CALIBRATION_SAMPLES = 200;

hexplorer::Orientation filter;
hexplorer::Biases bias;

static void write_reg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

// 14 bayt: ax ay az temp gx gy gz (her biri 16 bit, buyuk-sonlu)
static bool read_raw(hexplorer::RawSample& s) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
    int16_t v[7];
    for (int i = 0; i < 7; ++i) {
        uint8_t hi = Wire.read();
        uint8_t lo = Wire.read();
        v[i] = (int16_t)((hi << 8) | lo);
    }
    s = {v[0], v[1], v[2], v[4], v[5], v[6]};
    return true;
}

static void calibrate_gyro() {
    float sx = 0, sy = 0, sz = 0;
    int n = 0;
    while (n < CALIBRATION_SAMPLES) {
        hexplorer::RawSample s;
        if (read_raw(s)) {
            sx += s.gx; sy += s.gy; sz += s.gz;
            ++n;
        }
        delay(10);
    }
    bias.gx = sx / n; bias.gy = sy / n; bias.gz = sz / n;
}

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);
    Wire.setClock(400000);
    write_reg(0x6B, 0x01);   // uyandir, saat = jiroskop PLL
    write_reg(0x1C, 0x08);   // ivme +-4 g
    write_reg(0x1B, 0x08);   // jiroskop +-500 dps
    write_reg(0x1A, 0x03);   // sayisal alcak geciren filtre ~44 Hz
    delay(100);
    Serial.println("# imu_tilt: jiroskop kalibrasyonu, karti durgun tut");
    calibrate_gyro();
    Serial.println("# hazir");
}

void loop() {
    static uint32_t last_us = micros();
    static uint32_t next_us = last_us;
    next_us += PERIOD_US;
    int32_t wait = (int32_t)(next_us - micros());
    if (wait > 0) delayMicroseconds(wait);

    uint32_t now = micros();
    float dt = (now - last_us) * 1e-6f;
    last_us = now;

    hexplorer::RawSample raw;
    if (!read_raw(raw)) {
        Serial.println("# MPU6050 okunamadi (kablolari kontrol et)");
        return;
    }
    float a[3], g[3];
    hexplorer::to_si(raw, bias, a, g);
    hexplorer::Attitude att;
    if (!filter.update({a[0], a[1], a[2]}, {g[0], g[1], g[2]}, dt, att)) return;   // ilk yercekimi orneklerini bekler

    Serial.printf("roll_deg:%.1f,pitch_deg:%.1f,flipped:%d\n",
                  att.roll_rad * 57.29578f, att.pitch_rad * 57.29578f, att.upside_down ? 100 : 0);
}
