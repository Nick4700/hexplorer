// Test-only: the part of the Arduino-ESP32 core and FreeRTOS that the firmware uses, with the real signatures.
// Lets esp32/*.cpp go through g++ -fsyntax-only on a PC.
#pragma once
#include <stdint.h>
#include <stddef.h>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
typedef uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef void (*TaskFunction_t)(void*);
#define pdMS_TO_TICKS(ms) (ms)
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
void delay(uint32_t ms);
uint32_t micros();
uint32_t millis();
TickType_t xTaskGetTickCount();
void vTaskDelay(TickType_t t);
void vTaskDelayUntil(TickType_t* last, TickType_t inc);
int xTaskCreatePinnedToCore(TaskFunction_t, const char*, uint32_t, void*, int, TaskHandle_t*, int core);
struct HardwareSerial {
  void begin(unsigned long baud);
  int printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
};
extern HardwareSerial Serial;
