#include "host/mock_hal.h"

#include <chrono>

uint32_t MockHal::clockUs() {
  using namespace std::chrono;
  static const auto t0 = steady_clock::now();
  return (uint32_t)duration_cast<microseconds>(steady_clock::now() - t0).count() + 1000000u;   // start at 1 s
}
