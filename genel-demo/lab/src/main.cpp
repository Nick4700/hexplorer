// hexlab: the one place where we test the robot in simulation.
//   hexlab gui   [port]                                        the Lab as a web page: sliders, 3D robot, plots
//   hexlab run   <scenario.yaml>                               one scenario, readable report
//   hexlab sweep <scenario.yaml> <param=from:to:count> [<param2=...>] [--csv file]
//                                                              many runs in parallel, pass/fail table
//   hexlab limit <scenario.yaml> <param> <low> <high>          find where pass turns into fail (bisection)
//   hexlab params                                              list the numbers a sweep can change
//   hexlab prices <scenarios folder> <out.yaml>                measure the energy prices that hexnav uses
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <atomic>
#include <future>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "lab.hpp"
#include "prices.hpp"
#include "server.hpp"
#include "yaml_check.hpp"

using namespace hx;

namespace {

std::string env_or(const char* name, const std::string& fallback) {
    const char* v = std::getenv(name);
    return v ? v : fallback;
}

struct Axis { std::string key; double from, to; int count; };

Axis parse_axis(const std::string& arg) {
    const auto eq = arg.find('=');
    Axis a{arg.substr(0, eq), 0, 0, 1};
    if (eq == std::string::npos || std::sscanf(arg.c_str() + eq + 1, "%lf:%lf:%d", &a.from, &a.to, &a.count) != 3 || a.count < 1)
        throw std::runtime_error("expected param=from:to:count, got '" + arg + "'");
    return a;
}

double at(const Axis& a, int i) { return a.count == 1 ? a.from : a.from + (a.to - a.from) * i / (a.count - 1); }

Scenario with(Scenario s, const std::string& key, double v) {
    if (!set_param(s, key, v)) throw std::runtime_error("unknown parameter '" + key + "' (see: hexlab params)");
    return s;
}

std::string short_reason(const Result& r) { return r.pass ? "ok" : r.reasons.front(); }

int usage() {
    std::puts("usage: hexlab gui [port] [--everyone]     the Lab as a web page (default port 8800)\n"
              "       hexlab check [--no-sim]                    does geometry.yaml keep its own promises? (exit 1 if not)\n"
              "       hexlab run <scenario.yaml>\n"
              "       hexlab sweep <scenario.yaml> <param=from:to:count> [<param=from:to:count>] [--csv file]\n"
              "       hexlab limit <scenario.yaml> <param> <low> <high>\n"
              "       hexlab prices <scenarios folder> <out.yaml>     measure the energy prices for hexnav\n"
              "       hexlab params\n"
              "env: HX_GEOMETRY (default geometry/geometry.yaml), HX_MODEL (default geometry/models/hexplorer.xml)");
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) return usage();
    const std::string cmd = argv[1];
    try {
        if (cmd == "params") {
            for (const auto& p : param_names()) std::puts(p.c_str());
            return 0;
        }
        const std::string root = env_or("HX_ROOT", HEXLAB_REPO_ROOT);
        LabFiles files{env_or("HX_GEOMETRY", root + "/geometry/geometry.yaml"),
                       env_or("HX_MODEL", root + "/geometry/models/hexplorer.xml")};
        if (cmd == "gui") {      // hexlab gui [port] [--everyone]
            int port = 8800;
            bool everyone = false;
            for (int i = 2; i < argc; ++i) {
                if (std::string(argv[i]) == "--everyone") everyone = true;
                else port = std::atoi(argv[i]);
            }
            const RobotSpec spec = RobotSpec::load(files.geometry_yaml);
            return serve_gui(spec, files, env_or("HX_SCENARIOS", HEXLAB_SCENARIOS), env_or("HX_WEB", HEXLAB_WEB_DIR), port, everyone);
        }
        if (cmd == "check") {      // hexlab check [--no-sim]: does geometry.yaml keep its own promises?
            const bool sim = !(argc > 2 && std::string(argv[2]) == "--no-sim");
            int bad = 0;
            for (const Claim& c : check_design(files, sim ? env_or("HX_SCENARIOS", HEXLAB_SCENARIOS) : "")) {
                std::printf("%s  %-46s %s\n          %s\n", c.ok ? "ok  " : "FAIL", c.yaml_key.c_str(), c.what.c_str(), c.detail.c_str());
                bad += !c.ok;
            }
            std::printf("\n%s\n", bad ? "the design breaks the promises marked FAIL" : "the design keeps all its promises");
            return bad ? 1 : 0;
        }
        if (cmd == "prices" && argc == 4) {
            const RobotSpec spec = RobotSpec::load(files.geometry_yaml);
            const PriceReport p = lab_prices(spec, files, argv[2]);
            std::fputs(p.log.c_str(), stdout);
            std::ofstream(argv[3]) << p.yaml;
            std::printf("wrote %s\n", argv[3]);
            return 0;
        }
        if (argc < 3) return usage();
        const RobotSpec spec = RobotSpec::load(files.geometry_yaml);
        const Scenario base = Scenario::load(argv[2]);

        if (cmd == "run") {
            const Result r = run_scenario(files, base);
            std::puts(describe(base, r).c_str());
            return r.pass ? 0 : 1;
        }

        if (cmd == "limit" && argc == 6) {   // bisection: assumes "easy end passes, hard end fails" (or the reverse)
            const std::string key = argv[3];
            double lo = std::atof(argv[4]), hi = std::atof(argv[5]);
            const bool lo_pass = run_scenario(files, with(base, key, lo)).pass, hi_pass = run_scenario(files, with(base, key, hi)).pass;
            if (lo_pass == hi_pass) {
                std::printf("both ends %s: no limit between %g and %g\n", lo_pass ? "pass" : "fail", lo, hi);
                return 1;
            }
            for (int i = 0; i < 8; ++i) {
                const double mid = (lo + hi) / 2;
                (run_scenario(files, with(base, key, mid)).pass == lo_pass ? lo : hi) = mid;
            }
            std::printf("%s: %s up to about %g, %s from about %g\n", key.c_str(), lo_pass ? "passes" : "fails", lo,
                        lo_pass ? "fails" : "passes", hi);
            return 0;
        }

        if (cmd == "sweep" && argc >= 4) {
            std::vector<Axis> axes;
            std::string csv;
            for (int i = 3; i < argc; ++i) {
                if (std::string(argv[i]) == "--csv" && i + 1 < argc) csv = argv[++i];
                else axes.push_back(parse_axis(argv[i]));
            }
            if (axes.empty() || axes.size() > 2) return usage();
            const Axis& A = axes[0];
            const Axis B = axes.size() == 2 ? axes[1] : Axis{"", 0, 0, 1};

            // One run per cell, at most one thread per CPU core; every run builds its own model and data.
            const size_t workers = std::max(1u, std::thread::hardware_concurrency());
            std::vector<Result> res(static_cast<size_t>(A.count) * B.count);
            std::vector<std::thread> pool;
            std::atomic<size_t> next{0};
            for (size_t w = 0; w < workers; ++w)
                pool.emplace_back([&] {
                    for (size_t k; (k = next++) < res.size();) {
                        Scenario s = with(base, A.key, at(A, static_cast<int>(k / B.count)));
                        if (!B.key.empty()) s = with(s, B.key, at(B, static_cast<int>(k % B.count)));
                        res[k] = run_scenario(files, s);
                    }
                });
            for (auto& t : pool) t.join();

            std::printf("%-12s", (A.key + " \\ " + (B.key.empty() ? "" : B.key)).c_str());
            for (int j = 0; j < B.count; ++j) std::printf(" %-12g", B.key.empty() ? 0.0 : at(B, j));
            std::puts("");
            for (int i = 0; i < A.count; ++i) {
                std::printf("%-12g", at(A, i));
                for (int j = 0; j < B.count; ++j) std::printf(" %-12s", short_reason(res[i * B.count + j]).c_str());
                std::puts("");
            }
            if (!csv.empty()) {
                std::ofstream f(csv);
                f << A.key << "," << (B.key.empty() ? "none" : B.key) << ",pass,reasons,end_x,speed,tilt_max_deg,femur_peak\n";
                for (int i = 0; i < A.count; ++i)
                    for (int j = 0; j < B.count; ++j) {
                        const Result& r = res[i * B.count + j];
                        std::string why;
                        for (const auto& x : r.reasons) why += (why.empty() ? "" : "+") + x;
                        f << at(A, i) << "," << (B.key.empty() ? 0.0 : at(B, j)) << "," << r.pass << "," << why << "," << r.end_x
                          << "," << r.speed << "," << r.tilt_max_deg << "," << r.femur_peak << "\n";
                    }
                std::printf("wrote %s\n", csv.c_str());
            }
            return 0;
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "hexlab: %s\n", e.what());
        return 2;
    }
    return usage();
}
