#include "grid.hpp"

#include <cmath>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace nav {

Grid::Grid(int width, int height, double cell_size, State fill)
    : w_(width), h_(height), cell_(cell_size), s_(static_cast<size_t>(width) * height, fill),
      t_(static_cast<size_t>(width) * height, Terrain::Flat),
      z_(static_cast<size_t>(width) * height, 0.0) {}

void Grid::set_elevation(int c, int r, double metres) {
    if (!inside(c, r)) throw std::out_of_range("Grid::set_elevation outside the grid");
    z_[idx(c, r)] = metres;
}

void Grid::apply_height_rows(const std::vector<std::string>& rows) {
    if (static_cast<int>(rows.size()) != h_) throw std::runtime_error("heights: wrong number of rows");
    for (int r = 0; r < h_; ++r) {
        if (static_cast<int>(rows[r].size()) != w_) throw std::runtime_error("heights: row has the wrong length");
        for (int c = 0; c < w_; ++c) {
            const char ch = rows[r][c];
            if (ch == '.') continue;
            if (ch < '0' || ch > '9') throw std::runtime_error(std::string("heights: unknown symbol '") + ch + "'");
            z_[idx(c, r)] = (ch - '0') * unit_;
        }
    }
}

void Grid::set(int c, int r, State s, Terrain t) {
    if (!inside(c, r)) throw std::out_of_range("Grid::set outside the grid");
    s_[idx(c, r)] = s;
    t_[idx(c, r)] = t;
}

int Grid::count(State s) const {
    int n = 0;
    for (State x : s_) n += (x == s);
    return n;
}

Cell Grid::cell_at(double x, double y) const {
    return Cell{static_cast<int>(std::floor(x / cell_)), static_cast<int>(std::floor(y / cell_))};
}

void Grid::centre(Cell c, double& x, double& y) const {
    x = (c.c + 0.5) * cell_;
    y = (c.r + 0.5) * cell_;
}

Grid Grid::from_rows(const std::vector<std::string>& rows, double cell_size) {
    if (rows.empty()) throw std::runtime_error("map has no rows");
    const int w = static_cast<int>(rows[0].size()), h = static_cast<int>(rows.size());
    Grid g(w, h, cell_size);
    for (int r = 0; r < h; ++r) {
        if (static_cast<int>(rows[r].size()) != w) throw std::runtime_error("map rows have different lengths");
        for (int c = 0; c < w; ++c) {
            switch (rows[r][c]) {
                case '.': g.set(c, r, State::Free, Terrain::Flat); break;
                case '~': g.set(c, r, State::Free, Terrain::Rough); break;
                case '#': g.set(c, r, State::Blocked); break;
                case '?': g.set(c, r, State::Unknown); break;
                default: throw std::runtime_error(std::string("unknown map symbol '") + rows[r][c] + "'");
            }
        }
    }
    return g;
}

char Grid::symbol(int c, int r) const {
    if (state(c, r) == State::Blocked) return '#';
    if (state(c, r) == State::Unknown) return '?';
    switch (terrain(c, r)) {
        case Terrain::Rough: return '~';
        default: return '.';
    }
}

static Cell read_cell(const YAML::Node& n, const char* key) {
    if (!n.IsSequence() || n.size() != 2) throw std::runtime_error(std::string("'") + key + "' must be [column, row]");
    return Cell{n[0].as<int>(), n[1].as<int>()};
}

MapFile MapFile::load(const std::string& path) {
    YAML::Node y = YAML::LoadFile(path);
    if (!y["cell_size"]) throw std::runtime_error(path + ": missing key 'cell_size'");
    if (!y["rows"]) throw std::runtime_error(path + ": missing key 'rows'");
    MapFile m;
    m.grid = Grid::from_rows(y["rows"].as<std::vector<std::string>>(), y["cell_size"].as<double>());
    if (y["height_unit_m"]) m.grid.set_height_unit(y["height_unit_m"].as<double>());
    if (y["heights"]) m.grid.apply_height_rows(y["heights"].as<std::vector<std::string>>());
    if (y["start"]) { m.start = read_cell(y["start"], "start"); m.has_start = true; }
    if (y["goal"]) { m.goal = read_cell(y["goal"], "goal"); m.has_goal = true; }
    if (y["scan_from"])
        for (const auto& n : y["scan_from"]) m.scan_from.push_back(read_cell(n, "scan_from"));
    return m;
}

}  // namespace nav
