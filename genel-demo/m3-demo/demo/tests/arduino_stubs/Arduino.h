// Yalnizca test icin: Arduino/ESP32 cekirdeginin kullandigimiz kismi, gercek imzalariyla.
// Amac: .ino dosyalari bilgisayarda soz dizimi ve tur denetiminden gecsin (g++ -fsyntax-only).
#pragma once
#include <stdint.h>
#include <stddef.h>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
uint32_t micros();
struct HardwareSerial {
    void begin(unsigned long baud);
    size_t println(const char*);
    size_t print(const char*);
    int printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
};
extern HardwareSerial Serial;
