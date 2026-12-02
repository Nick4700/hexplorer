#include "../../src/estimation/orientation.h"

#include <cassert>
#include <iostream>

int main() {
    hexplorer::Orientation filter;
    hexplorer::Attitude attitude{};
    const auto verify = [&](hexplorer::Vector3 accel, hexplorer::Vector3 gyro) {
        assert(filter.update(accel, gyro, 0.02f, attitude));
    };

    verify({0, 0, 9.81f}, {});
    assert(!attitude.upside_down);
    assert(std::abs(attitude.roll_rad) < 0.001f && std::abs(attitude.pitch_rad) < 0.001f);
    for (int i = 0; i < 50; ++i) verify({}, {3.141593f, 0, 0});
    assert(attitude.upside_down && std::abs(std::abs(attitude.roll_rad) - 3.141593f) < 0.01f);
    for (int i = 0; i < 50; ++i) verify({}, {-3.141593f, 0, 0});
    assert(!attitude.upside_down);

    hexplorer::Orientation tilted;
    assert(tilted.update({-4.905f, 0, 8.4957f}, {}, 0.02f, attitude));
    assert(std::abs(attitude.pitch_rad - 0.523599f) < 0.001f);
    assert(!tilted.update({}, {}, 0.f, attitude));

    hexplorer::Orientation inverted_start;
    assert(inverted_start.update({0, 0, -9.81f}, {}, 0.02f, attitude));
    assert(attitude.upside_down);
    std::cout << "Orientation: PASS\n";
}
