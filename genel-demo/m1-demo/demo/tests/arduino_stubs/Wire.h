#pragma once
#include <stdint.h>
#include <stddef.h>
struct TwoWire {
    bool begin(int sda = -1, int scl = -1, uint32_t freq = 0);
    void setClock(uint32_t);
    void beginTransmission(uint8_t);
    size_t write(uint8_t);
    uint8_t endTransmission(bool sendStop = true);
};
extern TwoWire Wire;
