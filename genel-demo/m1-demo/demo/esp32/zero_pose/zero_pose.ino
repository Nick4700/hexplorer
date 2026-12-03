// M1 demo: hold the hexapod in the ZERO POSE and stand still.
//
// Zero pose (interfaces/conventions.md section 4): every joint at 0 = coxa straight out, femur horizontal, tibia pointing
// straight down. It is also the calibration pose. The pulse of each servo comes from zero_pose_table.h, which is generated
// from interfaces/calibration.yaml (python tools/gen_zero_pose.py): pulse = center + direction * offset * us_per_rad.
// While the calibration is still the placeholder (offset 0) every servo gets 1500 us.
//
// Hardware (same pins as M2's firmware, m2-demo/firmware/src/esp32/pins.h):
//   ESP32 GPIO21 (SDA) and GPIO22 (SCL) -> both PCA9685 boards (board 0 at 0x40 = left legs, board 1 at 0x41 = right legs)
//   ESP32 GPIO27 -> OE of both boards (active LOW), with a 10 k pull-up to 3V3 so the servos stay off while the ESP32 boots
//   ESP32 GPIO2  -> on-board LED.   Servo power (5-6 V from the bucks) goes to the V+ rails of the boards, NOT through the ESP32.
//   All grounds joined. Arduino IDE: board "ESP32 Dev Module", Serial Monitor 115200, no extra library (only Wire).
//
// What happens: 5 s countdown (servo outputs OFF, LED blinks) -> all 18 pulses are written while OE is still high ->
// OE goes low and the robot holds the zero pose. SAFETY: put the robot on a stand with the legs free, servo power OFF while
// you upload, and switch servo power on only when you are ready. Tibia straight down means the feet touch the table at once.
//
// Serial commands (115200, end with Enter):
//   z            hold the zero pose (default after the countdown)
//   o            release: all outputs off and OE high (servos go limp)
//   s <i> <us>   servo i (0..17) to a raw pulse in us, limited to its own limits; prints the offset to put in calibration.yaml
//                (use it on the zero-pose jig to find each servo's offset, then run the generator and re-upload)
//   ?            print the table
#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

#include "zero_pose_table.h"

static const uint8_t  kPinSda = 21, kPinScl = 22, kPinOe = 27, kPinLed = 2;
static const uint32_t kI2cHz = 400000;
static const uint32_t kCountdownMs = 5000;
static const uint8_t  kPrescale50Hz = 121;      // round(25 MHz / (4096 * 50 Hz)) - 1

static bool boardOk[2] = {false, false};
static bool holding = false;
static char lineBuf[40];
static uint8_t lineLen = 0;

static bool pcaWrite8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// MODE1 0x00, MODE2 0x01, PRESCALE 0xFE, LED0_ON_L 0x06 (+4 per channel)
static bool pcaInit(uint8_t addr) {
  if (!pcaWrite8(addr, 0x00, 0x10)) return false;       // sleep, so the prescaler can be changed
  pcaWrite8(addr, 0x01, 0x04);                          // totem-pole outputs
  pcaWrite8(addr, 0xFE, kPrescale50Hz);                 // 50 Hz servo frame
  pcaWrite8(addr, 0x00, 0x20);                          // wake, auto-increment
  delay(5);
  pcaWrite8(addr, 0x00, 0xA0);                          // restart, auto-increment
  return true;
}

static bool pcaSetTicks(uint8_t addr, uint8_t ch, uint16_t off_ticks) {   // pulse starts at tick 0, ends at off_ticks
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(0x06 + 4 * ch));
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)(off_ticks & 0xFF));
  Wire.write((uint8_t)(off_ticks >> 8));
  return Wire.endTransmission() == 0;
}

static bool pcaChannelOff(uint8_t addr, uint8_t ch) {                      // OFF register bit 12 = channel fully off
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(0x06 + 4 * ch));
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)0x10);
  return Wire.endTransmission() == 0;
}

static uint16_t usToTicks(float us) {
  int t = (int)(us * kTicksPerPeriod / kPeriodUs + 0.5f);
  if (t < 1) t = 1;                                      // 0 would mean "off"
  if (t > kTicksPerPeriod - 1) t = kTicksPerPeriod - 1;
  return (uint16_t)t;
}

static void outputsEnable(bool on) { digitalWrite(kPinOe, on ? LOW : HIGH); }

static void writeZeroPose() {
  for (int s = 0; s < 18; ++s) {
    const ZeroServo& z = kZero[s];
    if (boardOk[z.board]) pcaSetTicks(kBoardAddr[z.board], z.channel, z.ticks);
  }
}

static void holdZeroPose() {
  outputsEnable(false);          // pulses first, outputs on afterwards: no stray pulse when OE falls
  writeZeroPose();
  delay(20);
  outputsEnable(true);
  holding = true;
  Serial.println("# zero pose held: 18 servos");
}

static void release() {
  outputsEnable(false);
  for (int s = 0; s < 18; ++s) {
    const ZeroServo& z = kZero[s];
    if (boardOk[z.board]) pcaChannelOff(kBoardAddr[z.board], z.channel);
  }
  holding = false;
  Serial.println("# released: outputs off, servos limp");
}

static void printTable() {
  Serial.printf("# boards: 0x%02X %s, 0x%02X %s\n", kBoardAddr[0], boardOk[0] ? "found" : "NOT FOUND",
                kBoardAddr[1], boardOk[1] ? "found" : "NOT FOUND");
  for (int s = 0; s < 18; ++s) {
    const ZeroServo& z = kZero[s];
    Serial.printf("# servo %2d  board %d ch %2d  zero pulse %7.1f us  (limits %d..%d)\n", s, z.board, z.channel,
                  z.pulse_us, z.min_us, z.max_us);
  }
}

static void servoRaw(int i, float us) {
  if (i < 0 || i > 17) { Serial.println("# servo must be 0..17"); return; }
  const ZeroServo& z = kZero[i];
  if (us < z.min_us) us = z.min_us;
  if (us > z.max_us) us = z.max_us;
  if (!boardOk[z.board]) { Serial.println("# that board was not found"); return; }
  pcaSetTicks(kBoardAddr[z.board], z.channel, usToTicks(us));
  outputsEnable(true);
  const float offset = (us - kCenterUs) / (z.direction * kUsPerRad);
  Serial.printf("# servo %d at %.1f us -> offset_rad %.4f (put this in calibration.yaml if this is the zero pose)\n", i, us, offset);
}

static void handleLine(char* line) {
  int i = 0;
  float us = 0;
  if (line[0] == 'z') holdZeroPose();
  else if (line[0] == 'o') release();
  else if (line[0] == '?') printTable();
  else if (line[0] == 's' && sscanf(line + 1, "%d %f", &i, &us) == 2) servoRaw(i, us);
  else if (line[0] != 0) Serial.println("# commands: z (zero pose), o (release), s <i> <us>, ?");
}

static void pollSerial() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == '\n' || c == '\r') {
      lineBuf[lineLen] = 0;
      handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = (char)c;
    }
  }
}

void setup() {
  pinMode(kPinOe, OUTPUT);
  outputsEnable(false);                                  // servos off from the very first instant
  pinMode(kPinLed, OUTPUT);
  Serial.begin(115200);
  delay(300);
  Serial.println("# zero_pose: hexapod zero pose (all joints at 0)");
  Wire.begin(kPinSda, kPinScl, kI2cHz);
  boardOk[0] = pcaInit(kBoardAddr[0]);
  boardOk[1] = pcaInit(kBoardAddr[1]);
  printTable();
  if (!boardOk[0] || !boardOk[1]) Serial.println("# WARNING: a servo board did not answer: check I2C wiring and addresses (0x40 / 0x41)");
  for (uint32_t t = 0; t < kCountdownMs; t += 250) {      // time to step back, with the servo outputs still off
    digitalWrite(kPinLed, (t / 250) % 2 ? HIGH : LOW);
    delay(250);
  }
  digitalWrite(kPinLed, HIGH);
  holdZeroPose();
}

void loop() {
  pollSerial();
  delay(5);
}
