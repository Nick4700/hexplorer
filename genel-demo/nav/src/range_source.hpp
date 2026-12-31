// RangeSource: anything that measures distances around the robot. The map code does not care which one it is.
// Today: SimulatedRays (a virtual sensor in a known world). Later: the real ToF ring or a real lidar behind the same interface.
#pragma once
#include <random>
#include <string>
#include <vector>

#include "grid.hpp"

namespace nav {

struct Pose { double x = 0, y = 0, yaw = 0; };   // metres, metres, radians (same axes as the grid)

// One beam of a sensor, in the body frame.
struct Beam { double ox = 0, oy = 0, angle = 0; };   // origin offset (m) and direction (rad)

struct Reading {
    double x = 0, y = 0;     // world position the beam started from
    double angle = 0;        // world direction (rad)
    double range = 0;        // metres to the first thing it hit, or max_range if nothing
    double noise_std = 0;    // how far off the range can be (standard deviation, metres): the map keeps clear of this much before the end
    bool hit = false;
};

class RangeSource {
public:
    virtual ~RangeSource() = default;
    virtual std::vector<Reading> scan(const Pose& pose) = 0;
};

// What a sensor is: its beams, range limits and noise. Read from config/sensors.yaml (and geometry.yaml for the ToF ring).
struct SensorProfile {
    std::string name;
    std::vector<Beam> beams;
    double min_range = 0, max_range = 0, noise_std = 0;

    // geometry_yaml is only read when the profile says `from_geometry: true` (beams come from geometry.yaml sensors.tof.units).
    static SensorProfile load(const std::string& sensors_yaml, const std::string& name, const std::string& geometry_yaml);
};

// Casts each beam through a ground-truth grid (exact square-by-square walk). The beam is a thin line (the real 25 degree cone is ignored).
class SimulatedRays : public RangeSource {
public:
    SimulatedRays(const Grid& world, SensorProfile profile, unsigned seed = 1);
    std::vector<Reading> scan(const Pose& pose) override;
    // Distance from (x, y) along `angle` to the first blocked square; max_range if none within it.
    double cast(double x, double y, double angle, bool& hit) const;

private:
    const Grid& world_;
    SensorProfile p_;
    std::mt19937 rng_;
};

}  // namespace nav
