#include "server.hpp"

#include <httplib.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

#include "web_params.hpp"
#include "yaml_check.hpp"

namespace hx {
namespace {

namespace fs = std::filesystem;

std::string slurp(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

std::string num(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.6g", v);
    return b;
}

std::string reasons_text(const Result& r) {
    std::string s;
    for (const auto& x : r.reasons) s += (s.empty() ? "" : "+") + x;
    return s;
}

}  // namespace

int serve_gui(const RobotSpec& spec, const LabFiles& files, const std::string& scenarios_dir, const std::string& web_dir,
              int port, bool everyone) {
    const std::vector<DesignValue> yaml_design = design_defaults(files.geometry_yaml);
    std::map<std::string, Scenario> presets;
    std::vector<std::string> order;
    for (const auto& e : fs::directory_iterator(scenarios_dir))
        if (e.path().extension() == ".yaml") {
            try {
                Scenario s = Scenario::load(e.path().string());
                presets[s.name] = s;
                order.push_back(s.name);
            } catch (const std::exception& ex) {
                std::fprintf(stderr, "skipping %s: %s\n", e.path().string().c_str(), ex.what());
            }
        }
    std::sort(order.begin(), order.end());
    if (presets.empty()) { std::fprintf(stderr, "no scenarios in %s\n", scenarios_dir.c_str()); return 2; }

    // The scenario the page asked for: its preset (for walls and the like) plus the page's values.
    auto build = [&](const Flat& v) {
        const auto it = v.find("preset");
        const Scenario& base = presets.count(it == v.end() ? "" : it->second) ? presets.at(it->second) : presets.begin()->second;
        return scenario_from(base, v);
    };
    auto fail = [](httplib::Response& res, const std::string& why) {
        res.status = 400;
        res.set_content("{\"error\":\"" + json_escape(why) + "\"}", "application/json");
    };

    // Saved designs: one small yaml per design in lab/designs/, holding only the numbers that differ from geometry.yaml
    // (the same `design:` section a scenario file uses). geometry.yaml itself is never written.
    const fs::path designs_dir = fs::path(scenarios_dir).parent_path() / "designs";
    auto designs_json = [&]() {
        std::vector<fs::path> files_found;
        if (fs::exists(designs_dir))
            for (const auto& e : fs::directory_iterator(designs_dir))
                if (e.path().extension() == ".yaml") files_found.push_back(e.path());
        std::sort(files_found.begin(), files_found.end());
        std::ostringstream o;
        o << "{\"designs\":[";
        bool first = true;
        for (const auto& f : files_found) {
            try {
                const YAML::Node y = YAML::LoadFile(f.string());
                std::ostringstream vals;
                bool vf = true;
                if (const YAML::Node d = y["design"])
                    for (const auto& kv : d)
                        for (const auto& it : design_items())
                            if (it.key == kv.first.as<std::string>()) {
                                vals << (vf ? "" : ",") << "\"d_" << it.key << "\":" << num(kv.second.as<double>() / it.scale);
                                vf = false;
                            }
                const std::string name = y["name"] ? y["name"].as<std::string>() : f.stem().string();
                o << (first ? "" : ",") << "{\"name\":\"" << json_escape(name) << "\",\"values\":{" << vals.str() << "}}";
                first = false;
            } catch (const std::exception& ex) { std::fprintf(stderr, "skipping design %s: %s\n", f.string().c_str(), ex.what()); }
        }
        o << "]}";
        return o.str();
    };

    httplib::Server svr;
    svr.Get("/api/designs", [&](const httplib::Request&, httplib::Response& res) { res.set_content(designs_json(), "application/json"); });
    svr.Post("/api/designs/save", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            const Flat v = parse_flat_json(req.body);
            std::string name;
            for (char c : v.count("name") ? v.at("name") : "")
                if (std::isalnum(static_cast<unsigned char>(c)) || c == ' ' || c == '_' || c == '-') name += c;
            while (!name.empty() && name.back() == ' ') name.pop_back();
            if (name.empty() || name.size() > 40) throw std::runtime_error("give the design a name (letters, digits, space, - and _; at most 40)");
            const Scenario s = build(v);
            std::string file;
            for (char c : name) file += (c == ' ' ? '_' : c);
            fs::create_directories(designs_dir);
            std::ofstream f(designs_dir / (file + ".yaml"));
            f << "# A saved design: only the numbers that differ from geometry.yaml (SI units). Made by the Lab page.\n"
              << "name: " << name << "\ndesign:\n";
            for (const auto& y : yaml_design) {
                const auto it = s.design.find(y.key);
                if (it != s.design.end() && std::abs(it->second - y.si) > 1e-9 * std::max(1.0, std::abs(y.si))) f << "  " << y.key << ": " << num(it->second) << "\n";
            }
            if (!f) throw std::runtime_error("cannot write in " + designs_dir.string());
            f.close();
            res.set_content(designs_json(), "application/json");
        } catch (const std::exception& e) { fail(res, e.what()); }
    });
    // The robot's STL parts (the same files the MuJoCo model loads), for the 3D view.
    svr.set_mount_point("/meshes", files.model_xml.substr(0, files.model_xml.find_last_of("/\\") + 1) + "meshes");
    svr.Get("/", [&](const httplib::Request&, httplib::Response& res) {
        res.set_content(slurp(web_dir + "/index.html"), "text/html; charset=utf-8");
    });

    svr.Get("/api/info", [&](const httplib::Request&, httplib::Response& res) {
        std::ostringstream o;
        o << "{\"robot\":{\"legs\":" << spec.legs.size() << ",\"mass_kg\":" << num(spec.mass_total) << ",\"stall_torque\":"
          << num(spec.stall_torque) << ",\"version\":\"" << json_escape(spec.version) << "\"},\"controls\":[";
        const auto& c = controls();
        for (size_t i = 0; i < c.size(); ++i)
            o << (i ? "," : "") << "{\"key\":\"" << c[i].key << "\",\"label\":\"" << c[i].label << "\",\"unit\":\"" << c[i].unit
              << "\",\"group\":\"" << c[i].group << "\",\"min\":" << num(c[i].min) << ",\"max\":" << num(c[i].max)
              << ",\"step\":" << num(c[i].step) << "}";
        o << "],\"design\":[";
        const auto& di = design_items();
        for (size_t i = 0; i < di.size(); ++i) {
            const DesignValue* y = nullptr;
            for (const auto& v : yaml_design) if (v.key == di[i].key) y = &v;
            o << (i ? "," : "") << "{\"key\":\"d_" << di[i].key << "\",\"label\":\"" << di[i].label << "\",\"unit\":\"" << di[i].unit
              << "\",\"group\":\"" << di[i].group << "\",\"min\":" << num(di[i].min) << ",\"max\":" << num(di[i].max)
              << ",\"step\":" << num(di[i].step) << ",\"scale\":" << num(di[i].scale) << ",\"yaml\":" << num(y->si / di[i].scale) << ",\"status\":\"" << json_escape(y->status) << "\"}";
        }
        o << "],\"presets\":[";
        for (size_t i = 0; i < order.size(); ++i) o << (i ? "," : "") << scenario_json(spec, presets.at(order[i]), yaml_design);
        o << "]}";
        res.set_content(o.str(), "application/json");
    });

    svr.Post("/api/run", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            const Scenario s = build(parse_flat_json(req.body));
            Trace trace;
            const Result r = run_scenario(files, s, &trace);
            const double mass = RobotSpec::load(files.geometry_yaml, s.design).mass_total;
            res.set_content("{\"mass_kg\":" + num(mass) + ",\"shape\":" + shape_json(files.geometry_yaml, s.design) + ",\"result\":" + result_json(s, r) + ",\"trace\":" + trace_json(trace) + "}", "application/json");
        } catch (const std::exception& e) { fail(res, e.what()); }
    });

    // "Does this design keep the promises geometry.yaml makes?" (design what-ifs from the page included)
    svr.Post("/api/check", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            const Scenario s = build(parse_flat_json(req.body));
            std::ostringstream o;
            o << "{\"claims\":[";
            bool first = true;
            for (const Claim& c : check_design(files, scenarios_dir, s.design)) {
                o << (first ? "" : ",") << "{\"key\":\"" << json_escape(c.yaml_key) << "\",\"what\":\"" << json_escape(c.what) << "\",\"ok\":"
                  << (c.ok ? "true" : "false") << ",\"detail\":\"" << json_escape(c.detail) << "\"}";
                first = false;
            }
            o << "]}";
            res.set_content(o.str(), "application/json");
        } catch (const std::exception& e) { fail(res, e.what()); }
    });

    // "Where does it stop working?": the same bisection as `hexlab limit`, with the page's numbers.
    svr.Post("/api/limit", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            const Flat v = parse_flat_json(req.body);
            const Scenario base = build(v);
            const std::string key = v.at("key");
            double lo = std::atof(v.at("low").c_str()), hi = std::atof(v.at("high").c_str());
            auto passes = [&](double x) { Scenario s = base; if (!set_value(s, key, x)) throw std::runtime_error("unknown value " + key); return run_scenario(files, s).pass; };
            const bool lo_pass = passes(lo), hi_pass = passes(hi);
            if (lo_pass == hi_pass) {
                res.set_content(std::string("{\"found\":false,\"all_pass\":") + (lo_pass ? "true" : "false") + "}", "application/json");
                return;
            }
            for (int i = 0; i < 8; ++i) {
                const double mid = (lo + hi) / 2;
                (passes(mid) == lo_pass ? lo : hi) = mid;
            }
            res.set_content("{\"found\":true,\"easy_end_passes\":" + std::string(lo_pass ? "true" : "false") + ",\"low\":" + num(lo) +
                            ",\"high\":" + num(hi) + "}", "application/json");
        } catch (const std::exception& e) { fail(res, e.what()); }
    });

    // One value over a range, all runs in parallel.
    svr.Post("/api/sweep", [&](const httplib::Request& req, httplib::Response& res) {
        try {
            const Flat v = parse_flat_json(req.body);
            const Scenario base = build(v);
            const std::string key = v.at("key");
            const double from = std::atof(v.at("from").c_str()), to = std::atof(v.at("to").c_str());
            const int n = std::max(2, std::min(40, std::atoi(v.at("count").c_str())));
            std::vector<Result> out(n);
            std::vector<double> xs(n);
            std::atomic<int> next{0};
            std::vector<std::thread> pool;
            for (unsigned w = 0; w < std::max(1u, std::thread::hardware_concurrency()); ++w)
                pool.emplace_back([&] {
                    for (int k; (k = next++) < n;) {
                        xs[k] = from + (to - from) * k / (n - 1);
                        Scenario s = base;
                        set_value(s, key, xs[k]);
                        out[k] = run_scenario(files, s);
                    }
                });
            for (auto& t : pool) t.join();
            std::ostringstream o;
            o << "{\"key\":\"" << key << "\",\"rows\":[";
            for (int k = 0; k < n; ++k) {
                const Result& r = out[k];
                o << (k ? "," : "") << "{\"x\":" << num(xs[k]) << ",\"pass\":" << (r.pass ? "true" : "false") << ",\"why\":\""
                  << reasons_text(r) << "\",\"end_x\":" << num(r.end_x) << ",\"speed\":" << num(r.speed)
                  << ",\"tilt\":" << num(r.tilt_max_deg) << ",\"femur_peak\":" << num(r.femur_peak) << ",\"j_per_m\":"
                  << num(r.energy_dist_m > 0.01 ? r.energy_j / r.energy_dist_m : 0) << "}";
            }
            o << "]}";
            res.set_content(o.str(), "application/json");
        } catch (const std::exception& e) { fail(res, e.what()); }
    });

    const std::string host = everyone ? "0.0.0.0" : "127.0.0.1";
    if (!svr.bind_to_port(host.c_str(), port)) { std::fprintf(stderr, "hexlab: cannot use port %d (is another hexlab running?)\n", port); return 2; }
    const std::string url = "http://127.0.0.1:" + std::to_string(port);   // not "localhost": some browsers try IPv6 first and the server listens on IPv4
    std::printf("Lab page: %s   (leave this window open; stop with Ctrl+C)\n", url.c_str());
    if (everyone) std::printf("Other devices on this network: http://<this computer's address>:%d\n", port);
    std::fflush(stdout);
    if (!std::getenv("HX_NO_BROWSER")) {
#if defined(_WIN32)
        std::system(("start " + url).c_str());
#elif defined(__APPLE__)
        std::system(("open " + url + " >/dev/null 2>&1").c_str());
#else
        std::system(("xdg-open " + url + " >/dev/null 2>&1 &").c_str());
#endif
    }
    svr.listen_after_bind();
    return 0;
}

}  // namespace hx
