// M1 demo: tek bacakta kucuk, yavas test hareketi (coxa -> femur -> tibia, sirayla).
//
// Baglanti (ESP32 DevKit):
//   GPIO25 -> PCA9685 SDA (iki surucu de ayni hatta)
//   GPIO26 -> PCA9685 SCL
//   3V3 -> VCC (mantik), GND ortak. Servo gucu (5-6 V) surucunun V+ klemensine, ESP32'den GECMEZ.
//   Test edilen bacak: taranan ilk surucunun (genelde 0x40) kanallari:
//     kanal 0 = tibia, kanal 1 = femur, kanal 2 = coxa
//
// Guvenlik:
//   * Hareket kucuk: merkez 1500 us, en fazla +-15 derece (yaklasik +-170 us), hiz yaklasik 13 derece/sn.
//   * Merkez 1500 us gercek "sifir poz" olmayabilir (kalibrasyon yok). Bacak havada/serbest olsun.
//   * Servo gucunu geri sayim sirasinda ac: o sirada PCA9685 hic darbe uretmez, servo ani sicramaz.
//
// Seri komutlar (115200, Enter ile): s = dur (servolar gevsek), r = tekrar basla, ? = durum
#include <Arduino.h>
#include <Wire.h>

static const uint8_t  kPinSda = 25, kPinScl = 26;
static const uint32_t kI2cHz = 100000;               // jumper kablolarla guvenli olsun diye 100 kHz
static const uint8_t  kPrescale50Hz = 121;           // 50 Hz servo cercevesi

static const uint8_t kChTibia = 0, kChFemur = 1, kChCoxa = 2;

static const float kCenterUs   = 1500.0f;
static const float kUsPerDeg   = 636.6f * 3.14159265f / 180.0f;   // 636.6 us/rad -> ~11.1 us/derece
static const float kAmpCoxaDeg = 15.0f;
static const float kAmpFemurDeg = 12.0f;             // femur bacagin agirligini tasir, daha kucuk
static const float kAmpTibiaDeg = 15.0f;
static const int   kStepUs = 3;                      // her 20 ms'de 3 us -> 150 us/sn
static const int   kStepMs = 20;

static uint8_t addr = 0;
static bool running = true;
static float curUs[3] = {kCenterUs, kCenterUs, kCenterUs};

static bool pcaWrite8(uint8_t a, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool pcaInit(uint8_t a) {
  if (!pcaWrite8(a, 0x00, 0x10)) return false;       // sleep
  pcaWrite8(a, 0x01, 0x04);                          // totem-pole
  pcaWrite8(a, 0xFE, kPrescale50Hz);
  pcaWrite8(a, 0x00, 0x20);                          // wake
  delay(5);
  pcaWrite8(a, 0x00, 0xA0);                          // restart + auto-increment
  return true;
}

static void pcaPulseUs(uint8_t ch, float us) {
  int t = (int)(us * 4096.0f / 20000.0f + 0.5f);
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(0x06 + 4 * ch));
  Wire.write((uint8_t)0); Wire.write((uint8_t)0);
  Wire.write((uint8_t)(t & 0xFF)); Wire.write((uint8_t)(t >> 8));
  Wire.endTransmission();
}

static void pcaOff(uint8_t ch) {                     // kanal tamamen kapali: servo gevsek
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(0x06 + 4 * ch));
  Wire.write((uint8_t)0); Wire.write((uint8_t)0); Wire.write((uint8_t)0); Wire.write((uint8_t)0x10);
  Wire.endTransmission();
}

static void allOff() { pcaOff(kChTibia); pcaOff(kChFemur); pcaOff(kChCoxa); }

static void pollSerial() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == 's') { running = false; allOff(); Serial.println("# durdu, servolar gevsek (r = tekrar basla)"); }
    else if (c == 'r') { running = true; Serial.println("# basladi"); }
    else if (c == '?') Serial.printf("# surucu 0x%02X, %s\n", addr, running ? "calisiyor" : "durdu");
  }
}

// kanal ch'yi yavasca hedefe gotur. Durdurulursa false doner.
static bool moveTo(int idx, uint8_t ch, float targetUs) {
  while (fabsf(curUs[idx] - targetUs) > 0.5f) {
    pollSerial();
    if (!running) return false;
    float d = targetUs - curUs[idx];
    curUs[idx] += (d > 0 ? 1 : -1) * min((float)kStepUs, fabsf(d));
    pcaPulseUs(ch, curUs[idx]);
    delay(kStepMs);
  }
  return true;
}

static bool wiggle(int idx, uint8_t ch, const char* name, float ampDeg) {
  const float a = ampDeg * kUsPerDeg;
  Serial.printf("# %s: +%.0f, -%.0f derece\n", name, ampDeg, ampDeg);
  if (!moveTo(idx, ch, kCenterUs + a)) return false;
  delay(400);
  if (!moveTo(idx, ch, kCenterUs - a)) return false;
  delay(400);
  if (!moveTo(idx, ch, kCenterUs)) return false;
  delay(800);
  return true;
}

static void scanI2c() {
  Serial.println("# I2C taramasi (SDA=25, SCL=26):");
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("#   bulundu: 0x%02X\n", a);
      if (addr == 0 && a >= 0x40 && a <= 0x4F) addr = a;   // ilk PCA9685 benzeri adresi sec
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("# leg_test: tek bacak kucuk hareket testi");
  Wire.begin(kPinSda, kPinScl, kI2cHz);
  scanI2c();
  if (addr == 0 || !pcaInit(addr)) {
    Serial.println("# HATA: surucu bulunamadi. SDA/SCL kablolarini (25/26), VCC ve GND'yi kontrol et.");
    while (true) delay(1000);
  }
  Serial.printf("# kullanilan surucu: 0x%02X (0=tibia, 1=femur, 2=coxa)\n", addr);
  allOff();
  Serial.println("# 8 sn geri sayim: SERVO GUCUNU SIMDI AC, bacak serbest olsun. Durdurmak icin 's'.");
  for (int i = 8; i > 0; --i) { Serial.printf("# %d\n", i); delay(1000); }
  // merkeze ilk darbe: sicrama olabilir, bu yuzden bacak serbest olmali
  pcaPulseUs(kChCoxa, kCenterUs); pcaPulseUs(kChFemur, kCenterUs); pcaPulseUs(kChTibia, kCenterUs);
  delay(1500);
}

void loop() {
  pollSerial();
  if (!running) { delay(50); return; }
  if (!wiggle(2, kChCoxa, "coxa", kAmpCoxaDeg)) return;
  if (!wiggle(1, kChFemur, "femur", kAmpFemurDeg)) return;
  if (!wiggle(0, kChTibia, "tibia", kAmpTibiaDeg)) return;
  Serial.println("# tur bitti, tekrar");
  delay(1500);
}
