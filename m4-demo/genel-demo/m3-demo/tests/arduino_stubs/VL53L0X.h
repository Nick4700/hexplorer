#pragma once
#include <stdint.h>
// Pololu VL53L0X kutuphanesinin kullandigimiz API'si
class VL53L0X {
public:
    void setTimeout(uint16_t timeout);
    bool init(bool io_2v8 = true);
    void setAddress(uint8_t new_addr);
    void startContinuous(uint32_t period_ms = 0);
    uint16_t readRangeContinuousMillimeters();
    bool timeoutOccurred();
};
