// M3 bench: Arduino Mega 2560 + 1 x MPU6050 (gyro + accelerometer) + 1 x VL53L0X (ToF).
// The Mega only READS the sensors and prints one line per sample. All M3 maths (tilt, upside-down, what is ahead)
// runs on the laptop (mega_bench.py), because M3's code is on the laptop and an 8-bit AVR has no room for it.
//
// Wiring (Arduino Mega 2560, both sensors on the same I2C bus):
//   MPU6050 (GY-521 board):  VCC -> 5V   GND -> GND   SDA -> pin 20 (SDA)   SCL -> pin 21 (SCL)   AD0 -> GND (address 0x68)
//   VL53L0X (Pololu/Adafruit board with regulator): VIN -> 5V   GND -> GND   SDA -> pin 20   SCL -> pin 21   (address 0x29)
//   A bare VL53L0X chip is 3.3 V only: use a breakout with a regulator and level shifter, or power it from the 3.3 V pin.
//   Do NOT add extra pull-up resistors: the boards have them already. ESP32-CAM: see README (separate 5 V supply, Wi-Fi only).
// Mount the MPU6050 flat: chip up, X forward, Y left, Z up (the body frame of M3/M5). The ToF looks forward (+X).
//
// Library: Arduino IDE -> Library Manager -> "VL53L0X" (Pololu). Board: "Arduino Mega or Mega 2560". Serial speed 115200.
//
// Output line (about 20 per second); mega_bench.py reads it:
//     t_ms:12345,tof_mm:312,ax:0.12,ay:-0.03,az:9.81,gx:0.001,gy:0.000,gz:-0.002
// ax..az in m/s^2, gx..gz in rad/s (already SI, gyro zero point removed), tof_mm 0 = no reading, 1200 and above = out of range.
// Lines that start with # are messages for you (the laptop ignores them).
//
// Keep the board STILL for the first 2 seconds after reset: the gyro zero point is measured then.
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include "mpu6050_si.h"

static const uint8_t MPU_ADDR = 0x68;
static const uint16_t PERIOD_MS = 50;          // 20 Hz: one ToF reading per loop (the ToF takes up to ~30 ms)
static const int CALIBRATION_SAMPLES = 200;

VL53L0X tof;
hexplorer::Biases bias;

static void write_reg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

// 14 bytes: ax ay az temp gx gy gz (16 bit each, big endian)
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
    s.ax = v[0]; s.ay = v[1]; s.az = v[2];
    s.gx = v[4]; s.gy = v[5]; s.gz = v[6];
    return true;
}

static void fail(const char* msg) {
    for (;;) {
        Serial.print("# ERROR: ");
        Serial.println(msg);
        delay(1000);
    }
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
    Wire.begin();                 // Mega: SDA = pin 20, SCL = pin 21
    Wire.setClock(400000);

    write_reg(0x6B, 0x01);        // wake up, clock = gyro PLL
    write_reg(0x1C, 0x08);        // accelerometer +-4 g   (mpu6050_si.h assumes this)
    write_reg(0x1B, 0x08);        // gyro +-500 deg/s      (mpu6050_si.h assumes this)
    write_reg(0x1A, 0x03);        // digital low-pass filter about 44 Hz
    delay(100);

    tof.setTimeout(500);
    if (!tof.init()) fail("VL53L0X not found (check the wires)");
    tof.startContinuous(PERIOD_MS - 10);

    Serial.println("# mega_sensors: calibrating the gyro, keep the board still");
    calibrate_gyro();
    Serial.println("# ready");
}

void loop() {
    static uint32_t next_ms = millis();
    next_ms += PERIOD_MS;

    hexplorer::RawSample raw;
    if (!read_raw(raw)) {
        Serial.println("# MPU6050 not readable (check the wires)");
        delay(PERIOD_MS);
        return;
    }
    uint16_t d = tof.readRangeContinuousMillimeters();     // waits for the next reading
    if (tof.timeoutOccurred()) d = 0;

    float a[3], g[3];
    hexplorer::to_si(raw, bias, a, g);

    Serial.print("t_ms:");  Serial.print(millis());
    Serial.print(",tof_mm:"); Serial.print(d);
    Serial.print(",ax:"); Serial.print(a[0], 3);
    Serial.print(",ay:"); Serial.print(a[1], 3);
    Serial.print(",az:"); Serial.print(a[2], 3);
    Serial.print(",gx:"); Serial.print(g[0], 4);
    Serial.print(",gy:"); Serial.print(g[1], 4);
    Serial.print(",gz:"); Serial.println(g[2], 4);

    int32_t wait = (int32_t)(next_ms - millis());
    if (wait > 0) delay(wait);
    else next_ms = millis();
}
