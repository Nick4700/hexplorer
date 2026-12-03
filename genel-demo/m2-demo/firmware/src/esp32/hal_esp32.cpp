// ESP32 implementation of the hardware layer (manual 5; M2 S1). Needs the Arduino-ESP32 core and the libraries
// of platformio.ini. Not built on the host; tests/test_m2.py syntax-checks it against stubs.
#include "esp32/hal_esp32.h"

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <VL53L0X.h>
#include <Wire.h>

#include "esp32/pins.h"
#include "generated/hex_tables.h"

namespace {

bool present(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) out[i] = Wire.read();
  return true;
}

class Esp32Hal : public HexHal {
 public:
  uint32_t init() override {
    uint32_t faults = 0;
    pinMode(kPinOutputEnable, OUTPUT);
    digitalWrite(kPinOutputEnable, HIGH);       // servos disabled
    pinMode(kPinBuzzer, OUTPUT);
    pinMode(kPinLed, OUTPUT);
    pinMode(kPinEstop, INPUT_PULLUP);
    for (uint8_t p : kPinTofXshut) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }   // all ToF in reset first
    Wire.begin(kPinSda, kPinScl);
    Wire.setClock(kI2cHz);

    // servo drivers
    pca0_present_ = present(HEX_PCA_ADDR_0);
    pca1_present_ = present(HEX_PCA_ADDR_1);
    if (!pca0_present_ || !pca1_present_) faults |= HEX_FAULT_SERVO_DRIVER;
    if (pca0_present_) { pca_[0].begin(); pca_[0].setPWMFreq(50); }
    if (pca1_present_) { pca_[1].begin(); pca_[1].setPWMFreq(50); }
    Wire.setClock(kI2cHz);                       // the PCA library may reset the clock

    // IMU
    if (present(kAddrMpu)) {
      writeReg(kAddrMpu, 0x6B, 0x01);            // wake, clock = gyro PLL
      writeReg(kAddrMpu, 0x1C, 0x08);            // accel +-4 g  (8192 LSB/g)
      writeReg(kAddrMpu, 0x1B, 0x08);            // gyro +-500 dps (65.5 LSB/dps)
      writeReg(kAddrMpu, 0x1A, 0x03);            // digital low-pass ~44 Hz
      delay(100);
      calibrateGyro();                           // the robot must be still at boot
    } else {
      faults |= HEX_FAULT_IMU_MISSING;
    }

    // power monitor: shunt voltage register is read directly, no calibration register needed
    if (present(kAddrIna)) writeReg16(kAddrIna, 0x00, 0x4527);   // average 16, 1.1 ms conversions, continuous shunt + bus
    else faults |= HEX_FAULT_POWER_MISSING;

    // 7 ToF: one at a time out of reset, each moved to its own address
    for (int i = 0; i < HEX_NUM_TOF; ++i) {
      digitalWrite(kPinTofXshut[i], HIGH);
      delay(10);
      tof_[i].setTimeout(5);                     // a dead sensor must not stall the control loop
      if (tof_[i].init()) {
        tof_[i].setAddress(kTofBaseAddr + i);
        tof_[i].startContinuous(0);
        tof_ok_[i] = true;
      } else {
        tof_ok_[i] = false;
        faults |= HEX_FAULT_TOF_MISSING;
      }
    }
    return faults;
  }

  uint32_t nowUs() override { return micros(); }

  void setOutputEnable(bool on) override { digitalWrite(kPinOutputEnable, on ? LOW : HIGH); }

  bool writeServoTicks(const uint16_t ticks[HEX_SERVOS]) override {
    for (int s = 0; s < HEX_SERVOS; ++s) {
      const HexServoCal& c = kServoCal[s];
      if (!(c.board == 0 ? pca0_present_ : pca1_present_)) continue;
      // ticks 0 = channel fully off (OFF register bit 12); otherwise a pulse that starts at tick 0
      pca_[c.board].setPWM(c.channel, 0, ticks[s] ? ticks[s] : 4096);
    }
    return true;
  }

  bool readImu(HexImuSample& o) override {
    uint8_t b[14];
    if (!readRegs(kAddrMpu, 0x3B, b, 14)) return false;
    auto i16 = [&](int k) { return (int16_t)((b[k] << 8) | b[k + 1]); };
    constexpr float g = 9.80665f, deg = 0.017453292519943295f;
    // chip face up, X forward, Y left, Z up = body frame (same mounting as M3's demo)
    o.ax = i16(0) / 8192.0f * g;  o.ay = i16(2) / 8192.0f * g;  o.az = i16(4) / 8192.0f * g;
    o.gx = (i16(8) - bias_[0]) / 65.5f * deg;
    o.gy = (i16(10) - bias_[1]) / 65.5f * deg;
    o.gz = (i16(12) - bias_[2]) / 65.5f * deg;
    return true;
  }

  uint16_t readTofMm(int slot) override {
    if (!tof_ok_[slot]) return 0xFFFF;
    if ((tof_[slot].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return last_tof_[slot];   // not ready: keep last
    const uint16_t mm = tof_[slot].readRangeContinuousMillimeters();
    last_tof_[slot] = (tof_[slot].timeoutOccurred() || mm >= 8190) ? 0xFFFF : mm;
    return last_tof_[slot];
  }

  bool readPower(float& volts, float& amps) override {
    uint8_t b[2];
    if (!readRegs(kAddrIna, 0x02, b, 2)) return false;
    volts = (uint16_t)((b[0] << 8) | b[1]) * 0.00125f;          // 1.25 mV / LSB
    if (!readRegs(kAddrIna, 0x01, b, 2)) return false;
    amps = (int16_t)((b[0] << 8) | b[1]) * 2.5e-6f / kShuntOhm;  // 2.5 uV / LSB
    return true;
  }

  bool estopPressed() override { return digitalRead(kPinEstop) == LOW; }
  void setLed(bool on) override { digitalWrite(kPinLed, on ? HIGH : LOW); }
  void setBuzzer(bool on) override { digitalWrite(kPinBuzzer, on ? HIGH : LOW); }

 private:
  static void writeReg16(uint8_t addr, uint8_t reg, uint16_t v) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write((uint8_t)(v >> 8));
    Wire.write((uint8_t)(v & 0xFF));
    Wire.endTransmission();
  }

  void calibrateGyro() {
    float sum[3] = {0, 0, 0};
    int n = 0;
    for (int tries = 0; tries < 400 && n < 200; ++tries) {
      uint8_t b[14];
      if (readRegs(kAddrMpu, 0x3B, b, 14)) {
        for (int k = 0; k < 3; ++k) sum[k] += (int16_t)((b[8 + 2 * k] << 8) | b[9 + 2 * k]);
        ++n;
      }
      delay(5);
    }
    if (n) for (int k = 0; k < 3; ++k) bias_[k] = sum[k] / n;
  }

  Adafruit_PWMServoDriver pca_[2] = {Adafruit_PWMServoDriver(HEX_PCA_ADDR_0), Adafruit_PWMServoDriver(HEX_PCA_ADDR_1)};
  VL53L0X tof_[HEX_NUM_TOF];
  bool tof_ok_[HEX_NUM_TOF] = {};
  uint16_t last_tof_[HEX_NUM_TOF] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
  bool pca0_present_ = false, pca1_present_ = false;
  float bias_[3] = {0, 0, 0};
};

}  // namespace

HexHal& esp32Hal() {
  static Esp32Hal hal;
  return hal;
}
