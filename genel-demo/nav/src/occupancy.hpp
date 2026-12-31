// OccupancyMap: builds the map from range readings. A beam makes the squares it passes freer, and the square it ends in fuller.
#pragma once
#include <vector>

#include "grid.hpp"
#include "range_source.hpp"

namespace nav {

class OccupancyMap {
public:
    OccupancyMap(int width, int height, double cell_size);
    void integrate(const std::vector<Reading>& readings);
    Grid to_grid() const;   // unknown where nothing was measured; all free squares are flat ground

    // Counting constants of the method (not robot numbers). A pass weighs more than a hit, because sensor noise puts about half of
    // the hits of a wall into the free square in front of it; that square also gets passes from the other half, so it ends free.
    static constexpr float kHit = 0.85f, kPass = -1.2f, kLimit = 5.0f, kBlocked = 0.4f, kFree = -0.2f;

private:
    int w_, h_;
    double cell_;
    std::vector<float> lo_;   // log-odds: > 0 more likely blocked, < 0 more likely free, 0 never seen
};

}  // namespace nav
