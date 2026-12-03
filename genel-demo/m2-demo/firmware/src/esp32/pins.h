#pragma once
// Pin map of the main ESP32 DevKit V4. PROPOSED: electrical/README.md fixes only the I2C bus and the addresses
// (PCA9685 0x40/0x41, INA226 0x44, MPU6050 0x68, VL53L0X 0x30-0x36). The GPIO numbers below are M2's proposal,
// chosen away from the boot-strapping pins (0, 2, 5, 12, 15) and the flash pins (6-11); confirm with M1's harness.
#include <stdint.h>

constexpr uint8_t kPinSda = 21, kPinScl = 22;
constexpr uint32_t kI2cHz = 400000;

constexpr uint8_t kPinOutputEnable = 27;   // PCA9685 OE, active LOW, both boards. External 10k pull-up to 3V3 so servos are
                                           // off while the ESP32 boots or resets.
constexpr uint8_t kPinEstop   = 4;         // e-stop button to GND, INPUT_PULLUP, active LOW
constexpr uint8_t kPinBuzzer  = 25;        // active buzzer; independent of the hardware balance-lead alarm
constexpr uint8_t kPinLed     = 2;         // on-board LED (a boot-strap pin: LED only as an output after boot)

// VL53L0X XSHUT, slot order of manual 5.3: front_high, front_low, front_angled, left_front, left_rear, right_front, right_rear.
// The sensor of slot i gets I2C address 0x30 + i after boot.
constexpr uint8_t kPinTofXshut[7] = {13, 14, 16, 17, 18, 19, 23};
constexpr uint8_t kTofBaseAddr = 0x30;

constexpr uint8_t kAddrMpu = 0x68;
constexpr uint8_t kAddrIna = 0x44;
constexpr float kShuntOhm = 0.002f;        // ESTIMATE: M1's shunt value is not fixed yet (+-81.9 mV range = +-40 A at 2 mOhm)
