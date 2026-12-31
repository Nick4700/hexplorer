// Report: show the two paths side by side (text picture, summary lines, JSON file for the Map screen).
#pragma once
#include <string>

#include "grid.hpp"
#include "planner.hpp"

namespace nav {

// Text picture. '#' wall, '?' unknown, '~' rough, '.' flat and level, a digit 1-9 = raised ground (heights);
// 'o' only on the shortest path, '*' only on the cheapest-energy path, '+' on both; 'S' start, 'G' goal.
std::string ascii(const Grid& g, const Path& shortest, const Path& cheapest);

// A few readable lines: length and energy of both paths and how much energy the cheap path saves.
std::string summary(const Path& shortest, const Path& cheapest);

// {"cell_size":..,"width":..,"height":..,"rows":[..],"shortest":{..},"cheapest":{..}}
std::string to_json(const Grid& g, const Path& shortest, const Path& cheapest);

}  // namespace nav
