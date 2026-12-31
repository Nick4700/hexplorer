#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>

namespace nav {

namespace {
const int DC[8] = {1, 1, 0, -1, -1, -1, 0, 1};   // direction 0 = +x, then clockwise on screen (y grows down)
const int DR[8] = {0, 1, 1, 1, 0, -1, -1, -1};
const int NO_DIR = 8;                            // the robot has not moved yet: the first move has no turn

int dir_of(Cell a, Cell b) {
    for (int d = 0; d < 8; ++d)
        if (b.c - a.c == DC[d] && b.r - a.r == DR[d]) return d;
    throw std::logic_error("cells are not neighbours");
}

double turn_deg(int d1, int d2) {
    if (d1 == NO_DIR || d2 == NO_DIR) return 0;
    int diff = std::abs(d1 - d2);
    return 45.0 * std::min(diff, 8 - diff);
}

double step_dist(const Grid& g, int d) { return g.cell_size() * ((d % 2) ? std::sqrt(2.0) : 1.0); }

// Can the robot make the move a -> b? Not if it climbs too high in one move or the slope is too steep.
bool allowed(const Grid& g, const EnergyModel& e, Cell a, Cell b, int d) {
    const double dz = g.elevation(b.c, b.r) - g.elevation(a.c, a.r);
    if (dz > e.max_step_m) return false;
    const double slope = std::atan2(std::abs(dz), step_dist(g, d)) * 180.0 / 3.14159265358979323846;
    return slope <= e.max_slope_deg;
}

// Energy of the move a -> b, arriving with direction d, after a move with direction prev.
double move_energy(const Grid& g, const EnergyModel& e, Cell a, Cell b, int prev, int d) {
    const double dist = step_dist(g, d);
    const double dz = g.elevation(b.c, b.r) - g.elevation(a.c, a.r);
    const double slope = std::atan2(std::abs(dz), dist) * 180.0 / 3.14159265358979323846;
    // Ground factor: the average of the two squares (a move starts on one and ends on the other).
    const double ground = 0.5 * ((g.terrain(a.c, a.r) == Terrain::Rough ? e.rough_factor : 1.0) +
                                 (g.terrain(b.c, b.r) == Terrain::Rough ? e.rough_factor : 1.0));
    double j = e.flat_per_m * ground * e.slope_mult(slope) * dist + e.turn_per_deg * turn_deg(prev, d);
    if (dz > 0) j += e.climb_per_m * dz;
    return j;
}
}  // namespace

double path_length(const Grid& g, const std::vector<Cell>& cells) {
    double len = 0;
    for (size_t i = 1; i < cells.size(); ++i) len += step_dist(g, dir_of(cells[i - 1], cells[i]));
    return len;
}

double path_energy(const Grid& g, const EnergyModel& e, const std::vector<Cell>& cells) {
    double j = 0;
    int prev = NO_DIR;
    for (size_t i = 1; i < cells.size(); ++i) {
        int d = dir_of(cells[i - 1], cells[i]);
        j += move_energy(g, e, cells[i - 1], cells[i], prev, d);
        prev = d;
    }
    return j;
}

Path plan(const Grid& g, const EnergyModel& e, Cell start, Cell goal, Mode mode) {
    Path out;
    if (!g.passable(start.c, start.r) || !g.passable(goal.c, goal.r)) return out;

    // Cheapest possible price of one metre: makes the guess of the remaining cost never too high (so A* stays exact).
    double unit = 1.0;
    if (mode == Mode::Energy)
        unit = e.flat_per_m * e.smallest_factor();

    auto guess = [&](Cell c) {   // straight-line cost with 8 directions ("octile"), at the cheapest price
        double dx = std::abs(c.c - goal.c), dy = std::abs(c.r - goal.r);
        return unit * g.cell_size() * (dx + dy + (std::sqrt(2.0) - 2.0) * std::min(dx, dy));
    };

    // A state is a square plus the direction we arrived with (turning costs energy).
    const int W = g.width(), N = W * g.height() * 9;
    auto sid = [&](Cell c, int d) { return (c.r * W + c.c) * 9 + d; };
    std::vector<double> best(N, std::numeric_limits<double>::infinity());
    std::vector<int> parent(N, -1);
    using Item = std::pair<double, int>;   // (cost so far + guess, state)
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;

    best[sid(start, NO_DIR)] = 0;
    open.push({guess(start), sid(start, NO_DIR)});
    int end_state = -1;

    while (!open.empty()) {
        auto [f, s] = open.top();
        open.pop();
        const int d0 = s % 9, cell_id = s / 9;
        const Cell cur{cell_id % W, cell_id / W};
        const double cost = best[s];
        if (f > cost + guess(cur) + 1e-12) continue;   // an older, worse entry
        if (cur == goal) { end_state = s; break; }

        for (int d = 0; d < 8; ++d) {
            Cell nx{cur.c + DC[d], cur.r + DR[d]};
            if (!g.passable(nx.c, nx.r)) continue;
            if (!allowed(g, e, cur, nx, d)) continue;
            if (d % 2 && !(g.passable(cur.c + DC[d], cur.r) && g.passable(cur.c, cur.r + DR[d]))) continue;   // corner cut
            double step = (mode == Mode::Shortest) ? step_dist(g, d) : move_energy(g, e, cur, nx, d0, d);
            int ns = sid(nx, d);
            if (cost + step < best[ns] - 1e-12) {
                best[ns] = cost + step;
                parent[ns] = s;
                open.push({cost + step + guess(nx), ns});
            }
        }
    }
    if (end_state < 0) return out;

    for (int s = end_state; s >= 0; s = parent[s]) {
        int id = s / 9;
        out.cells.push_back(Cell{id % W, id / W});
    }
    std::reverse(out.cells.begin(), out.cells.end());
    out.found = true;
    out.length = path_length(g, out.cells);
    out.energy = path_energy(g, e, out.cells);
    return out;
}

}  // namespace nav
