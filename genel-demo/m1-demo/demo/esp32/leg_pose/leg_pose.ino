// M1 demo: tek bacak icin ORTA NOKTA ve ZERO POSE, senin baglantina gore.
//
// Baglanti:
//   GPIO25 -> PCA9685 SDA, GPIO26 -> PCA9685 SCL (iki surucu ayni hatta), 3V3 -> VCC, GND ortak.
//   Servo gucu (5-6 V) surucunun V+ klemensine. Bacak: taranan ilk surucunun (genelde 0x40)
//   kanal 0 = tibia, kanal 1 = femur, kanal 2 = coxa.
//
// Acilista servo cikislari KAPALI. Servo gucunu ac, sonra bir komut yaz. Seri monitor 115200, Enter ile:
//   m          orta nokta: uc servo da 1500 us (servonun mekanik ortasi, zero pose olmayabilir)
//   z          zero pose: kayitli darbeler (kalibre edilene kadar 1500 us, yani m ile ayni)
//   c <us>     coxa  icin ham darbe (1100..1900)      f <us>   femur icin      t <us>   tibia icin
//   w          o anki uc darbeyi ZERO POSE olarak flash'a kaydet (guc kesilse de kalir)
//   d          kayitli zero pose'u sifirla (hepsi 1500 us)
//   o          birak: cikislar kapali, servolar gevsek        ?   durumu yaz
//
// Zero pose = coxa dogruca disari, femur yatay, tibia dogruca asagi (interfaces/conventions.md).
// Kalibrasyon: m yaz, sonra c/f/t ile her eklemi zero pose'a getir, w yaz. Bir daha z ile ayni pozu bulursun.
// Ilk komutta servo mevcut konumdan merkeze sicrayabilir, bu yuzden bacak serbest olsun.
// Sonraki hareketler yavas (yaklasik 13 derece/sn) ve 1100..1900 us ile sinirli (yaklasik +-36 derece).
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <stdio.h>

static const uint8_t  kPinSda = 25, kPinScl = 26;
static const uint32_t kI2cHz = 100000;
static const uint8_t  kPrescale50Hz = 121;

static const uint8_t kCh[3] = {2, 1, 0};              // dizi sirasi: coxa, femur, tibia -> PCA kanali
static const char*   kName[3] = {"coxa", "femur", "tibia"};

static const float kCenterUs = 1500.0f;
static const float kMinUs = 1100.0f, kMaxUs = 1900.0f;
static const float kStepUs = 3.0f;                    // her 20 ms'de -> 150 us/sn
static const uint32_t kStepMs = 20;

static uint8_t addr = 0;
static Preferences prefs;
static float zeroUs[3] = {kCenterUs, kCenterUs, kCenterUs};
static float curUs[3] = {kCenterUs, kCenterUs, kCenterUs};
static float tgtUs[3] = {kCenterUs, kCenterUs, kCenterUs};
static bool  live[3] = {false, false, false};         // bu kanal su an darbe uretiyor mu
static char  lineBuf[40];
static uint8_t lineLen = 0;
static uint32_t lastStep = 0;

static bool pcaWrite8(uint8_t a, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool pcaInit(uint8_t a) {
  if (!pcaWrite8(a, 0x00, 0x10)) return false;
  pcaWrite8(a, 0x01, 0x04);
  pcaWrite8(a, 0xFE, kPrescale50Hz);
  pcaWrite8(a, 0x00, 0x20);
  delay(5);
  pcaWrite8(a, 0x00, 0xA0);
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

static void pcaOff(uint8_t ch) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(0x06 + 4 * ch));
  Wire.write((uint8_t)0); Wire.write((uint8_t)0); Wire.write((uint8_t)0); Wire.write((uint8_t)0x10);
  Wire.endTransmission();
}

static float clampUs(float us) { return us < kMinUs ? kMinUs : (us > kMaxUs ? kMaxUs : us); }

// eklem j icin hedef koy. Kanal ilk kez canliya geciyorsa konumu bilmiyoruz: dogrudan hedefe gider.
static void setTarget(int j, float us) {
  us = clampUs(us);
  tgtUs[j] = us;
  if (!live[j]) { live[j] = true; curUs[j] = us; pcaPulseUs(kCh[j], us); }
}

static void printState() {
  Serial.printf("# surucu 0x%02X\n", addr);
  for (int j = 0; j < 3; ++j)
    Serial.printf("#   %-5s kanal %d  simdi %s %.0f us  hedef %.0f us  kayitli zero %.0f us\n", kName[j], kCh[j],
                  live[j] ? "ACIK" : "kapali", curUs[j], tgtUs[j], zeroUs[j]);
}

static void saveZero() {
  for (int j = 0; j < 3; ++j) {
    if (!live[j]) { Serial.println("# once m veya z yaz: bazi servolar kapali, kaydedilmedi"); return; }
  }
  for (int j = 0; j < 3; ++j) zeroUs[j] = curUs[j];
  prefs.putFloat("coxa", zeroUs[0]);
  prefs.putFloat("femur", zeroUs[1]);
  prefs.putFloat("tibia", zeroUs[2]);
  Serial.printf("# zero pose kaydedildi: coxa %.0f, femur %.0f, tibia %.0f us\n", zeroUs[0], zeroUs[1], zeroUs[2]);
}

static void handleLine(char* l) {
  float us = 0;
  if (l[0] == 'm') {
    for (int j = 0; j < 3; ++j) setTarget(j, kCenterUs);
    Serial.println("# orta nokta (1500 us)");
  } else if (l[0] == 'z') {
    for (int j = 0; j < 3; ++j) setTarget(j, zeroUs[j]);
    Serial.printf("# zero pose: coxa %.0f, femur %.0f, tibia %.0f us\n", zeroUs[0], zeroUs[1], zeroUs[2]);
  } else if ((l[0] == 'c' || l[0] == 'f' || l[0] == 't') && sscanf(l + 1, "%f", &us) == 1) {
    int j = l[0] == 'c' ? 0 : (l[0] == 'f' ? 1 : 2);
    setTarget(j, us);
    Serial.printf("# %s -> %.0f us (sinir %.0f..%.0f)\n", kName[j], clampUs(us), kMinUs, kMaxUs);
  } else if (l[0] == 'w') saveZero();
  else if (l[0] == 'd') {
    for (int j = 0; j < 3; ++j) zeroUs[j] = kCenterUs;
    prefs.putFloat("coxa", kCenterUs); prefs.putFloat("femur", kCenterUs); prefs.putFloat("tibia", kCenterUs);
    Serial.println("# kayitli zero pose silindi (hepsi 1500 us)");
  } else if (l[0] == 'o') {
    for (int j = 0; j < 3; ++j) { pcaOff(kCh[j]); live[j] = false; }
    Serial.println("# birakildi: servolar gevsek");
  } else if (l[0] == '?') printState();
  else if (l[0] != 0) Serial.println("# komutlar: m, z, c <us>, f <us>, t <us>, w, d, o, ?");
}

static void pollSerial() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == '\n' || c == '\r') { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = (char)c;
  }
}

static void stepServos() {
  for (int j = 0; j < 3; ++j) {
    if (!live[j]) continue;
    float d = tgtUs[j] - curUs[j];
    if (fabsf(d) < 0.5f) continue;
    curUs[j] += (d > 0 ? 1 : -1) * (fabsf(d) < kStepUs ? fabsf(d) : kStepUs);
    pcaPulseUs(kCh[j], curUs[j]);
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("# leg_pose: orta nokta / zero pose (SDA=25, SCL=26)");
  Wire.begin(kPinSda, kPinScl, kI2cHz);
  for (uint8_t a = 0x40; a <= 0x4F; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("#   bulundu: 0x%02X\n", a); if (!addr) addr = a; }
  }
  if (!addr || !pcaInit(addr)) {
    Serial.println("# HATA: surucu bulunamadi. SDA(25)/SCL(26), VCC ve GND'yi kontrol et.");
    while (true) delay(1000);
  }
  for (int j = 0; j < 3; ++j) pcaOff(kCh[j]);
  prefs.begin("legpose", false);
  zeroUs[0] = clampUs(prefs.getFloat("coxa", kCenterUs));
  zeroUs[1] = clampUs(prefs.getFloat("femur", kCenterUs));
  zeroUs[2] = clampUs(prefs.getFloat("tibia", kCenterUs));
  printState();
  Serial.println("# servo cikislari KAPALI. Servo gucunu ac, sonra m (orta nokta) veya z (zero pose) yaz.");
}

void loop() {
  pollSerial();
  if (millis() - lastStep >= kStepMs) { lastStep = millis(); stepServos(); }
}
