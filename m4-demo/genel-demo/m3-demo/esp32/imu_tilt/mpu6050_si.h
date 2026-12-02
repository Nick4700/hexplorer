// MPU6050 ham sayilari -> SI birimleri (orientation.h'nin bekledigi: m/s^2 ve rad/s).
// Arduino'dan bagimsiz, yalnizca matematik: bilgisayarda test edilir (m3-demo/tests).
#pragma once
#include <stdint.h>

namespace hexplorer {

// Kayit ayarlari (imu_tilt.ino bunlari MPU6050'ye yazar):
//   ACCEL_CONFIG (0x1C) = 0x08 -> +-4 g   -> 8192 LSB/g
//   GYRO_CONFIG  (0x1B) = 0x08 -> +-500 dps -> 65.5 LSB/(deg/s)
// +-500 dps: hizli bir cevirmede (ters donme) 250 dps sinirinda sensor doyar ve aci kaybolur.
constexpr float kAccelLsbPerG = 8192.0f;
constexpr float kGyroLsbPerDps = 65.5f;
constexpr float kGravity = 9.80665f;
constexpr float kDegToRad = 0.017453292519943295f;

struct RawSample {
    int16_t ax, ay, az, gx, gy, gz;
};

struct Biases {
    float gx = 0.f, gy = 0.f, gz = 0.f;   // ham sayi cinsinden, durgun kalibrasyondan
};

inline float accel_to_ms2(int16_t raw) { return raw / kAccelLsbPerG * kGravity; }
inline float gyro_to_rads(int16_t raw, float bias_raw) { return (raw - bias_raw) / kGyroLsbPerDps * kDegToRad; }

// MPU6050 karti duz, cip yukari: X ileri, Y sol, Z yukari. Bu, orientation.h'nin govde ekseni
// (z yukari, roll = x etrafinda, pitch + = ileri eksen asagi). Eksen cevirmesi gerekmez.
inline void to_si(const RawSample& s, const Biases& b, float accel[3], float gyro[3]) {
    accel[0] = accel_to_ms2(s.ax);
    accel[1] = accel_to_ms2(s.ay);
    accel[2] = accel_to_ms2(s.az);
    gyro[0] = gyro_to_rads(s.gx, b.gx);
    gyro[1] = gyro_to_rads(s.gy, b.gy);
    gyro[2] = gyro_to_rads(s.gz, b.gz);
}

}  // namespace hexplorer
