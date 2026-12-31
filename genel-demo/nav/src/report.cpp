#include "report.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace nav {

namespace {
bool on(const Path& p, int c, int r) {
    return std::any_of(p.cells.begin(), p.cells.end(), [&](const Cell& x) { return x.c == c && x.r == r; });
}
void path_json(std::ostringstream& o, const char* name, const Path& p) {
    o << "\"" << name << "\":{\"found\":" << (p.found ? "true" : "false") << ",\"length\":" << p.length
      << ",\"energy\":" << p.energy << ",\"cells\":[";
    for (size_t i = 0; i < p.cells.size(); ++i) o << (i ? "," : "") << "[" << p.cells[i].c << "," << p.cells[i].r << "]";
    o << "]}";
}
}  // namespace

std::string ascii(const Grid& g, const Path& shortest, const Path& cheapest) {
    std::string out;
    for (int r = 0; r < g.height(); ++r) {
        for (int c = 0; c < g.width(); ++c) {
            char ch = g.symbol(c, r);
            if (ch == '.' && g.elevation(c, r) > 0)   // show the height level as a digit (one level = height_unit)
                ch = static_cast<char>('0' + std::min(9, static_cast<int>(std::lround(g.elevation(c, r) / g.height_unit()))));
            bool a = on(shortest, c, r), b = on(cheapest, c, r);
            if (a && b) ch = '+';
            else if (a) ch = 'o';
            else if (b) ch = '*';
            if (shortest.found && shortest.cells.front() == Cell{c, r}) ch = 'S';
            if (shortest.found && shortest.cells.back() == Cell{c, r}) ch = 'G';
            out += ch;
        }
        out += '\n';
    }
    return out;
}

std::string summary(const Path& shortest, const Path& cheapest) {
    char buf[400];
    if (!shortest.found || !cheapest.found) return "no path between the two points\n";
    double saved = shortest.energy > 0 ? 100.0 * (shortest.energy - cheapest.energy) / shortest.energy : 0.0;
    std::snprintf(buf, sizeof buf,
                  "shortest path     length %.3f m   energy %.2f\n"
                  "cheapest (energy) length %.3f m   energy %.2f\n"
                  "the cheapest path uses %.1f%% less energy and is %.1f%% longer\n",
                  shortest.length, shortest.energy, cheapest.length, cheapest.energy, saved,
                  shortest.length > 0 ? 100.0 * (cheapest.length - shortest.length) / shortest.length : 0.0);
    return buf;
}

std::string to_json(const Grid& g, const Path& shortest, const Path& cheapest) {
    std::ostringstream o;
    o << "{\"cell_size\":" << g.cell_size() << ",\"width\":" << g.width() << ",\"height\":" << g.height() << ",\"rows\":[";
    for (int r = 0; r < g.height(); ++r) {
        o << (r ? "," : "") << "\"";
        for (int c = 0; c < g.width(); ++c) o << g.symbol(c, r);
        o << "\"";
    }
    o << "],\"height_unit\":" << g.height_unit() << ",\"heights\":[";
    for (int r = 0; r < g.height(); ++r) {
        o << (r ? "," : "") << "\"";
        for (int c = 0; c < g.width(); ++c)
            o << (g.elevation(c, r) > 0 ? static_cast<char>('0' + std::min(9, static_cast<int>(std::lround(g.elevation(c, r) / g.height_unit())))) : '.');
        o << "\"";
    }
    o << "],";
    path_json(o, "shortest", shortest);
    o << ",";
    path_json(o, "cheapest", cheapest);
    o << "}\n";
    return o.str();
}

}  // namespace nav
