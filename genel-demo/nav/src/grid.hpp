// Grid: the map, in 2.5D. A grid of squares seen from above. Each square is free, blocked or unknown,
// has a ground type (flat or rough) and a height above the floor level (metres).
#pragma once
#include <string>
#include <vector>

namespace nav {

enum class State : unsigned char { Unknown, Free, Blocked };
enum class Terrain : unsigned char { Flat, Rough };

struct Cell {
    int c = 0, r = 0;   // column (x), row (y)
    bool operator==(const Cell& o) const { return c == o.c && r == o.r; }
};

class Grid {
public:
    Grid() = default;
    Grid(int width, int height, double cell_size, State fill = State::Unknown);

    int width() const { return w_; }
    int height() const { return h_; }
    double cell_size() const { return cell_; }
    bool inside(int c, int r) const { return c >= 0 && r >= 0 && c < w_ && r < h_; }
    State state(int c, int r) const { return s_[idx(c, r)]; }
    Terrain terrain(int c, int r) const { return t_[idx(c, r)]; }
    double elevation(int c, int r) const { return z_[idx(c, r)]; }   // metres above the floor level
    void set(int c, int r, State s, Terrain t = Terrain::Flat);
    void set_elevation(int c, int r, double metres);
    bool passable(int c, int r) const { return inside(c, r) && state(c, r) == State::Free; }
    int count(State s) const;

    // One text digit of height on a printed map stands for this many metres (only used when reading and printing).
    double height_unit() const { return unit_; }
    void set_height_unit(double metres) { unit_ = metres; }

    // Cell containing a world point, and the centre of a cell (x to the right, y down the rows, metres).
    Cell cell_at(double x, double y) const;
    void centre(Cell c, double& x, double& y) const;

    // Rows of characters: '.' flat  '~' rough  '#' blocked  '?' unknown.
    static Grid from_rows(const std::vector<std::string>& rows, double cell_size);
    // Heights as rows of digits '0'..'9' (times height_unit); '.' means 0. Same size as the map.
    void apply_height_rows(const std::vector<std::string>& rows);
    char symbol(int c, int r) const;

private:
    int idx(int c, int r) const { return r * w_ + c; }
    int w_ = 0, h_ = 0;
    double cell_ = 0.1, unit_ = 0.005;
    std::vector<State> s_;
    std::vector<Terrain> t_;
    std::vector<double> z_;
};

// A map file: the grid plus optional start, goal and the places to scan from.
struct MapFile {
    Grid grid;
    bool has_start = false, has_goal = false;
    Cell start, goal;
    std::vector<Cell> scan_from;
    static MapFile load(const std::string& path);   // throws std::runtime_error naming the missing key
};

}  // namespace nav
