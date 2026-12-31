#include "occupancy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nav {

OccupancyMap::OccupancyMap(int width, int height, double cell_size)
    : w_(width), h_(height), cell_(cell_size), lo_(static_cast<size_t>(width) * height, 0.0f) {}

void OccupancyMap::integrate(const std::vector<Reading>& readings) {
    auto add = [&](int c, int r, float v) {
        if (c < 0 || r < 0 || c >= w_ || r >= h_) return;
        float& x = lo_[r * w_ + c];
        x = std::clamp(x + v, -kLimit, kLimit);
    };
    const double inf = std::numeric_limits<double>::infinity();
    for (const Reading& rd : readings) {
        // The squares the beam crosses, walked one by one (the same walk the simulated sensor uses),
        // from the start square to the square holding the end point.
        const double dx = std::cos(rd.angle), dy = std::sin(rd.angle);
        int c = static_cast<int>(std::floor(rd.x / cell_)), r = static_cast<int>(std::floor(rd.y / cell_));
        const int sc = dx > 0 ? 1 : -1, sr = dy > 0 ? 1 : -1;
        double tmx = std::abs(dx) < 1e-12 ? inf : ((dx > 0 ? c + 1 : c) * cell_ - rd.x) / dx;
        double tmy = std::abs(dy) < 1e-12 ? inf : ((dy > 0 ? r + 1 : r) * cell_ - rd.y) / dy;
        const double tdx = std::abs(dx) < 1e-12 ? inf : cell_ / std::abs(dx);
        const double tdy = std::abs(dy) < 1e-12 ? inf : cell_ / std::abs(dy);
        const double reach = rd.range + (rd.hit ? 1e-9 : 0.0);   // a hit that ends exactly on a square edge belongs to the square it touches
        struct Visit { int c, r; double t; };   // a square and the distance at which the beam entered it
        std::vector<Visit> seen{{c, r, 0.0}};
        while (std::min(tmx, tmy) < reach) {
            double t;
            if (tmx < tmy) { t = tmx; tmx += tdx; c += sc; }
            else { t = tmy; tmy += tdy; r += sr; }
            seen.push_back({c, r, t});
        }
        // Squares just before the end point are within the sensor's error (a noisy end point can lie inside a wall):
        // they get no "free" mark. Only squares entered further than 2 x noise before the end do.
        for (size_t i = 0; i + 1 < seen.size(); ++i)
            if (seen[i].t < rd.range - 2.0 * rd.noise_std) add(seen[i].c, seen[i].r, kPass);
        add(seen.back().c, seen.back().r, rd.hit ? kHit : kPass);
    }
}

Grid OccupancyMap::to_grid() const {
    Grid g(w_, h_, cell_);
    for (int r = 0; r < h_; ++r)
        for (int c = 0; c < w_; ++c) {
            float v = lo_[r * w_ + c];
            if (v > kBlocked) g.set(c, r, State::Blocked);
            else if (v < kFree) g.set(c, r, State::Free);
        }
    return g;
}

}  // namespace nav
