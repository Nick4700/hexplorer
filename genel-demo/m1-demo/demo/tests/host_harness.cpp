// Runs zero_pose.ino on the PC against a fake Arduino core: a fake I2C bus and fake pins that LOG every action.
// Usage: host_harness [command-line-for-the-serial-port ...]   Each argument is typed into the serial port after setup().
// Output, one event per line:  PIN <n> <0|1>   I2C <addr> <byte> <byte> ...   SERIAL <text>   AFTER_SETUP / AFTER_CMD <k>
#include <stdarg.h>
#include <stdio.h>
#include <string>
#include <vector>

#include <Arduino.h>
#include <Wire.h>

static std::string rx;                  // characters "typed" on the serial port
static size_t rx_pos = 0;
static int cur_addr = -1;
static std::vector<int> cur_bytes;

void pinMode(uint8_t pin, uint8_t) { printf("PINMODE %d\n", pin); }
void digitalWrite(uint8_t pin, uint8_t val) { printf("PIN %d %d\n", pin, val); }
void delay(uint32_t) {}
void HardwareSerial::begin(unsigned long) {}
size_t HardwareSerial::println(const char* s) { printf("SERIAL %s\n", s); return 0; }
size_t HardwareSerial::print(const char* s) { printf("SERIAL %s", s); return 0; }
int HardwareSerial::printf(const char* fmt, ...) {
    char buf[256];
    va_list ap; va_start(ap, fmt); int n = vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    std::string t(buf);
    while (!t.empty() && t.back() == '\n') t.pop_back();
    ::printf("SERIAL %s\n", t.c_str());
    return n;
}
int HardwareSerial::available() { return (int)(rx.size() - rx_pos); }
int HardwareSerial::read() { return rx_pos < rx.size() ? (unsigned char)rx[rx_pos++] : -1; }
HardwareSerial Serial;

bool TwoWire::begin(int, int, uint32_t) { return true; }
void TwoWire::setClock(uint32_t) {}
void TwoWire::beginTransmission(uint8_t a) { cur_addr = a; cur_bytes.clear(); }
size_t TwoWire::write(uint8_t b) { cur_bytes.push_back(b); return 1; }
uint8_t TwoWire::endTransmission(bool) {
    printf("I2C 0x%02X", cur_addr);
    for (int b : cur_bytes) printf(" %02X", b);
    printf("\n");
    return 0;
}
TwoWire Wire;

#include "../esp32/zero_pose/zero_pose.ino"

int main(int argc, char** argv) {
    setup();
    printf("AFTER_SETUP\n");
    for (int k = 1; k < argc; ++k) {
        rx = std::string(argv[k]) + "\n";
        rx_pos = 0;
        loop();
        printf("AFTER_CMD %d\n", k);
    }
    return 0;
}
