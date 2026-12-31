// hexnav: scan an area, build a map, find the shortest path and the cheapest-energy path between two points.
//   hexnav plan <map.yaml> [start c,r] [goal c,r] [--json out.json] [--energy file]
//   hexnav demo <world.yaml> [--sensor tof_ring|lidar_2d] [--json out.json]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

#include "cost.hpp"
#include "grid.hpp"
#include "occupancy.hpp"
#include "planner.hpp"
#include "pose.hpp"
#include "range_source.hpp"
#include "report.hpp"

using namespace nav;

namespace {
std::string env_or(const char* name, const std::string& fallback) {
    const char* v = std::getenv(name);
    return (v && *v) ? v : fallback;
}

int usage() {
    std::puts("usage: hexnav plan <map.yaml> [c,r c,r] [--json out.json] [--energy file]\n"
              "                                      shortest and cheapest path between two squares\n"
              "       hexnav demo <world.yaml> [--sensor <profile>] [--json out.json] [--energy file]\n"
              "                                      scan the world, build the map, plan start -> goal on the map\n"
              "Settings: config/energy.yaml (prices), config/sensors.yaml (sensor profiles); folder set by HX_NAV.");
    return 2;
}

bool parse_cell(const std::string& s, Cell& out) {
    return std::sscanf(s.c_str(), "%d,%d", &out.c, &out.r) == 2;
}

int plan_and_print(const Grid& g, const EnergyModel& e, Cell a, Cell b, const std::string& json) {
    Path sp = plan(g, e, a, b, Mode::Shortest), ch = plan(g, e, a, b, Mode::Energy);
    std::fputs(ascii(g, sp, ch).c_str(), stdout);
    std::puts("legend: S start, G goal, o shortest only, * cheapest only, + both, ~ rough, ^ step, # wall, ? unknown");
    std::fputs(summary(sp, ch).c_str(), stdout);
    if (!json.empty()) {
        std::ofstream(json) << to_json(g, sp, ch);
        std::printf("wrote %s\n", json.c_str());
    }
    return (sp.found && ch.found) ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) return usage();
    const std::string cmd = argv[1], mapfile = argv[2];
    const std::string nav_dir = env_or("HX_NAV", HEXNAV_DIR);
    const std::string repo = env_or("HX_ROOT", HEXNAV_REPO_ROOT);
    std::string json, sensor = "tof_ring", energy_file;
    std::vector<std::string> extra;
    for (int i = 3; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--json" && i + 1 < argc) json = argv[++i];
        else if (a == "--sensor" && i + 1 < argc) sensor = argv[++i];
        else if (a == "--energy" && i + 1 < argc) energy_file = argv[++i];
        else extra.push_back(a);
    }
    try {
        const EnergyModel energy = EnergyModel::load(!energy_file.empty() ? energy_file : env_or("HX_ENERGY", nav_dir + "/config/energy.yaml"));
        MapFile map = MapFile::load(mapfile);
        Cell a = map.start, b = map.goal;
        if (extra.size() == 2) {
            if (!parse_cell(extra[0], a) || !parse_cell(extra[1], b)) return usage();
        } else if (!map.has_start || !map.has_goal) {
            std::puts("the map file has no start/goal: give them as  c,r c,r");
            return 2;
        }

        if (cmd == "plan") return plan_and_print(map.grid, energy, a, b, json);

        if (cmd == "demo") {
            const std::string sensors_yaml = nav_dir + "/config/sensors.yaml";
            SensorProfile prof = SensorProfile::load(sensors_yaml, sensor, env_or("HX_GEOMETRY", repo + "/geometry/geometry.yaml"));
            SimulatedRays rays(map.grid, prof);
            OccupancyMap built(map.grid.width(), map.grid.height(), map.grid.cell_size());
            const int stops = 36;   // turn on the spot in 10 degree steps and measure at each stop
            for (Cell s : map.scan_from) {
                Pose p;
                map.grid.centre(s, p.x, p.y);
                for (int i = 0; i < stops; ++i) {
                    p.yaw = i * 2 * 3.14159265358979323846 / stops;
                    built.integrate(rays.scan(p));
                }
            }
            Grid seen = built.to_grid();
            seen.set_height_unit(map.grid.height_unit());
            // The scan sees walls but not the ground type or height: copy them from the world for squares we saw as free
            // (a real robot needs a height sensor for this; here it is the simulated truth).
            for (int r = 0; r < seen.height(); ++r)
                for (int c = 0; c < seen.width(); ++c)
                    if (seen.state(c, r) == State::Free) { seen.set(c, r, State::Free, map.grid.terrain(c, r)); seen.set_elevation(c, r, map.grid.elevation(c, r)); }
            std::printf("sensor %s: %d beams, range %.2f m, scanned from %zu place(s)\n", prof.name.c_str(),
                        static_cast<int>(prof.beams.size()), prof.max_range, map.scan_from.size());
            std::printf("map built: %d free, %d blocked, %d unknown squares\n", seen.count(State::Free),
                        seen.count(State::Blocked), seen.count(State::Unknown));
            return plan_and_print(seen, energy, a, b, json);
        }
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "error: %s\n", ex.what());
        return 2;
    }
    return usage();
}
