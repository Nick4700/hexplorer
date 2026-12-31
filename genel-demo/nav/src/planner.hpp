// Planner: A* on the grid. Same code finds the shortest path (price = distance) or the cheapest in energy.
#pragma once
#include <vector>

#include "cost.hpp"
#include "grid.hpp"

namespace nav {

enum class Mode { Shortest, Energy };

struct Path {
    bool found = false;
    std::vector<Cell> cells;   // start ... goal
    double length = 0;         // metres
    double energy = 0;         // energy units, always measured with the energy model (also for the shortest path)
};

// Moves go to the 8 neighbours. A diagonal move may not cut the corner of a blocked or unknown square.
// Unknown squares cannot be walked on.
Path plan(const Grid& g, const EnergyModel& e, Cell start, Cell goal, Mode mode);

double path_length(const Grid& g, const std::vector<Cell>& cells);
double path_energy(const Grid& g, const EnergyModel& e, const std::vector<Cell>& cells);

}  // namespace nav
