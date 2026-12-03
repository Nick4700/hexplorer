// Test only: the part of the Arduino/ESP32 core that zero_pose.ino uses, with the real signatures.
#pragma once
#include <stdint.h>
#include <stddef.h>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
void delay(uint32_t ms);
struct HardwareSerial {
    void begin(unsigned long baud);
    size_t println(const char*);
    size_t print(const char*);
    int printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    int available();
    int read();
};
extern HardwareSerial Serial;
