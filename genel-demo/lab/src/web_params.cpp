#include "web_params.hpp"

#include "design.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

namespace hx {

Flat parse_flat_json(const std::string& t) {
    Flat out;
    size_t i = 0;
    auto skip = [&] { while (i < t.size() && std::isspace(static_cast<unsigned char>(t[i]))) ++i; };
    auto str = [&] {
        std::string s;
        if (t[i] != '"') throw std::runtime_error("json: expected a quote");
        for (++i; i < t.size() && t[i] != '"'; ++i) s += (t[i] == '\\' && i + 1 < t.size()) ? t[++i] : t[i];
        ++i;
        return s;
    };
    skip();
    if (i >= t.size() || t[i] != '{') throw std::runtime_error("json: expected {");
    for (++i;;) {
        skip();
        if (i < t.size() && t[i] == '}') break;
        const std::string key = str();
        skip();
        if (i >= t.size() || t[i] != ':') throw std::runtime_error("json: expected : after " + key);
        ++i; skip();
        if (i < t.size() && t[i] == '"') out[key] = str();
        else {
            const size_t b = i;
            while (i < t.size() && t[i] != ',' && t[i] != '}' && !std::isspace(static_cast<unsigned char>(t[i]))) ++i;
            out[key] = t.substr(b, i - b);
        }
        skip();
        if (i < t.size() && t[i] == ',') ++i;
    }
    return out;
}

std::string json_escape(const std::string& s) {
    std::string o;
    for (char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if (c == '\n') o += "\\n";
        else o += c;
    }
    return o;
}

const std::vector<Control>& controls() {
    static const std::vector<Control> c = {
        {"step_length", "Step length", "m", "Gait", -0.08, 0.10, 0.005},
        {"step_height", "Step height", "m", "Gait", 0.005, 0.05, 0.0025},
        {"speed", "Gait speed", "cycles/s", "Gait", 0.1, 1.5, 0.05},
        {"turn_deg_per_step", "Turn per step", "deg", "Gait", -15, 15, 0.5},
        {"body_height", "Body height", "m", "Gait", 0.02, 0.10, 0.0025},
        {"payload_kg", "Extra weight carried", "kg", "Load", 0, 1.0, 0.05},
        {"mass_scale", "All masses x", "", "Load", 0.5, 2.0, 0.05},
        {"friction", "Floor friction", "", "Floor", 0.0, 1.5, 0.05},
        {"ramp_angle_deg", "Ramp angle (0 = none)", "deg", "Floor", 0, 35, 1},
        {"ramp_x", "Ramp starts at", "m", "Floor", 0.05, 0.6, 0.01},
        {"step_up_height", "Step height (0 = none)", "m", "Floor", 0, 0.06, 0.0025},
        {"step_x", "Step starts at", "m", "Floor", 0.05, 0.6, 0.01},
        {"seconds", "Run time", "s", "Run", 4, 30, 1},
        {"min_forward_m", "Must get at least", "m", "Pass if", 0, 1.0, 0.025},
        {"max_tilt_deg", "Tilt at most", "deg", "Pass if", 5, 45, 1},
    };
    return c;
}

bool set_value(Scenario& s, const std::string& key, double v) {
    if (key.rfind("d_", 0) == 0) {                          // a design value, in the page's unit
        for (const auto& d : design_items())
            if (d.key == key.substr(2)) { s.design[d.key] = v * d.scale; return true; }
        return false;
    }
    if (key == "step_length") return set_param(s, "gait.step_length", v);
    if (key == "step_height") return set_param(s, "gait.step_height", v);
    if (key == "speed") return set_param(s, "gait.speed", v);
    if (key == "turn_deg_per_step") return set_param(s, "gait.turn_deg_per_step", v);
    if (key == "body_height") return set_param(s, "gait.body_height", v);
    if (key == "payload_kg") return set_param(s, "robot.payload_kg", v);
    if (key == "mass_scale") return set_param(s, "robot.mass_scale", v);
    if (key == "stall_torque") return set_param(s, "robot.stall_torque", v);
    if (key == "friction") return set_param(s, "terrain.friction", v);
    if (key == "ramp_angle_deg") {
        if (v <= 0) s.ramps.clear();
        else { if (s.ramps.empty()) s.ramps.push_back({}); s.ramps[0].angle_deg = v; }
        return true;
    }
    if (key == "ramp_x") { if (!s.ramps.empty()) s.ramps[0].x = v; return true; }
    if (key == "step_up_height") {
        if (v <= 0) s.steps.clear();
        else { if (s.steps.empty()) s.steps.push_back({}); s.steps[0].height = v; }
        return true;
    }
    if (key == "step_x") { if (!s.steps.empty()) s.steps[0].x = v; return true; }
    if (key == "seconds") { s.seconds = v; return true; }
    if (key == "min_forward_m") { s.min_forward_m = v; return true; }
    if (key == "max_tilt_deg") { s.max_tilt_deg = v; return true; }
    return false;
}

namespace {
std::string num(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.6g", v);
    return b;
}
}  // namespace

std::string scenario_json(const RobotSpec& spec, const Scenario& s, const std::vector<DesignValue>& yaml_design) {
    std::ostringstream o;
    o << "{\"name\":\"" << json_escape(s.name) << "\",\"gait\":\"" << s.gait.name << "\""
      << ",\"step_length\":" << num(s.gait.step_length) << ",\"step_height\":" << num(s.gait.step_height)
      << ",\"speed\":" << num(s.gait.speed) << ",\"turn_deg_per_step\":" << num(s.gait.yaw_step * 180 / 3.14159265358979)
      << ",\"body_height\":" << num(s.gait.femur_height > 0 ? s.gait.femur_height : spec.nominal_height)
      << ",\"payload_kg\":" << num(s.payload_kg) << ",\"mass_scale\":" << num(s.mass_scale)
      << ",\"friction\":" << num(s.friction >= 0 ? s.friction : 0.8)
      << ",\"ramp_angle_deg\":" << num(s.ramps.empty() ? 0 : s.ramps[0].angle_deg)
      << ",\"ramp_x\":" << num(s.ramps.empty() ? 0.14 : s.ramps[0].x)
      << ",\"step_up_height\":" << num(s.steps.empty() ? 0 : s.steps[0].height)
      << ",\"step_x\":" << num(s.steps.empty() ? 0.14 : s.steps[0].x)
      << ",\"seconds\":" << num(s.seconds) << ",\"min_forward_m\":" << num(s.min_forward_m)
      << ",\"max_tilt_deg\":" << num(s.max_tilt_deg);
    for (const auto& d : design_items()) {
        double si = 0;
        for (const auto& y : yaml_design) if (y.key == d.key) si = y.si;
        if (auto it = s.design.find(d.key); it != s.design.end()) si = it->second;
        o << ",\"d_" << d.key << "\":" << num(si / d.scale);
    }
    o << ",\"walls\":[";
    for (size_t i = 0; i < s.walls.size(); ++i)
        o << (i ? "," : "") << "[" << num(s.walls[i][0]) << "," << num(s.walls[i][1]) << "," << num(s.walls[i][2]) << "," << num(s.walls[i][3]) << "]";
    o << "]}";
    return o.str();
}

Scenario scenario_from(const Scenario& preset, const Flat& values) {
    Scenario s = preset;
    // Ramp and step positions first, so an angle or height that arrives later has something to move.
    for (const auto& kv : values) {
        if (kv.first == "gait") { s.gait.name = kv.second; continue; }
        bool not_a_value = false;       // these ask for a limit or a sweep, they are not scenario values
        for (const char* extra : {"preset", "name", "key", "low", "high", "from", "to", "count"})
            if (kv.first == extra) not_a_value = true;
        if (not_a_value) continue;
        char* end = nullptr;
        const double v = std::strtod(kv.second.c_str(), &end);
        if (end == kv.second.c_str()) throw std::runtime_error("'" + kv.first + "' is not a number: " + kv.second);
        if (kv.first == "ramp_x" || kv.first == "step_x") continue;
        if (kv.first == "stall_torque") continue;                // now a design value
        if (!set_value(s, kv.first, v)) throw std::runtime_error("unknown value '" + kv.first + "'");
    }
    for (const char* k : {"ramp_x", "step_x"})
        if (auto it = values.find(k); it != values.end()) set_value(s, k, std::strtod(it->second.c_str(), nullptr));
    return s;
}

namespace {
template <class T, class F> void arr(std::ostringstream& o, const char* name, const std::vector<T>& v, F f) {
    o << "\"" << name << "\":[";
    for (size_t i = 0; i < v.size(); ++i) { if (i) o << ","; f(o, v[i]); }
    o << "]";
}
void nums(std::ostringstream& o, const std::vector<double>& v, int digits) {
    char b[40];
    o << "[";
    for (size_t i = 0; i < v.size(); ++i) { std::snprintf(b, sizeof b, "%.*f", digits, v[i]); o << (i ? "," : "") << b; }
    o << "]";
}
}  // namespace

std::string trace_json(const Trace& t) {
    std::ostringstream o;
    o << "{\"legs\":[";
    for (size_t i = 0; i < t.legs.size(); ++i) o << (i ? "," : "") << "\"" << t.legs[i] << "\"";
    o << "],";
    arr(o, "t", t.t, [](std::ostringstream& s, double v) { char b[32]; std::snprintf(b, sizeof b, "%.2f", v); s << b; });
    o << ",";
    arr(o, "phase", t.phase, [](std::ostringstream& s, double v) { char b[32]; std::snprintf(b, sizeof b, "%.3f", v); s << b; });
    o << ",";
    arr(o, "body", t.body, [](std::ostringstream& s, const std::array<double, 3>& v) { nums(s, {v[0], v[1], v[2]}, 4); });
    o << ",";
    arr(o, "rpy", t.rpy, [](std::ostringstream& s, const std::array<double, 3>& v) { nums(s, {v[0], v[1], v[2]}, 2); });
    o << ",";
    arr(o, "joints", t.joints, [](std::ostringstream& s, const std::vector<double>& v) { nums(s, v, 1); });
    o << ",";
    arr(o, "torque", t.torque, [](std::ostringstream& s, const std::vector<double>& v) { nums(s, v, 3); });
    o << ",";
    arr(o, "poses", t.poses, [](std::ostringstream& s, const std::vector<double>& v) { nums(s, v, 5); });
    o << ",";
    arr(o, "points", t.points, [](std::ostringstream& s, const std::vector<double>& v) { nums(s, v, 4); });
    o << ",";
    arr(o, "energy", t.energy, [](std::ostringstream& s, double v) { char b[32]; std::snprintf(b, sizeof b, "%.3f", v); s << b; });
    o << "}";
    return o.str();
}

std::string shape_json(const std::string& geometry_yaml, const Design& design) {
    YAML::Node g = YAML::LoadFile(geometry_yaml);
    apply_design(g, design);
    auto color = [&](const std::string& material) {
        std::string c = "[0.6,0.6,0.6]";
        if (YAML::Node m = g["materials"][material]) c = "[" + num(m[0].as<double>()) + "," + num(m[1].as<double>()) + "," + num(m[2].as<double>()) + "]";
        return c;
    };
    const YAML::Node b = g["body"];
    std::ostringstream o;
    o << "{\"plate_x\":[" << num(b["top_plate"]["extent_x"][0].as<double>()) << "," << num(b["top_plate"]["extent_x"][1].as<double>()) << "],"
      << "\"plate_y\":[" << num(b["top_plate"]["extent_y"][0].as<double>()) << "," << num(b["top_plate"]["extent_y"][1].as<double>()) << "],"
      << "\"top\":{\"z\":" << num(b["top_plate"]["top_z"].as<double>()) << ",\"t\":" << num(b["top_plate"]["thickness"].as<double>()) << ",\"color\":" << color("pla") << "},"
      << "\"bottom\":{\"z\":" << num(b["bottom_plate"]["top_z"].as<double>()) << ",\"t\":" << num(b["bottom_plate"]["thickness"].as<double>()) << ",\"color\":" << color("pla") << "},"
      << "\"foot_radius\":" << num(g["leg_chain"]["foot_radius"]["value"].as<double>()) << ",\"side\":{";
    bool first_leg = true;
    for (const auto& kv : g["legs"]) {
        o << (first_leg ? "" : ",") << "\"" << kv.first.as<std::string>() << "\":\"" << (kv.second["side"].as<std::string>() == "left" ? "L" : "R") << "\"";
        first_leg = false;
    }
    o << "},\"links\":{";      // which STL files make up each body, and their colours (the same files the MuJoCo model uses)
    bool first_link = true;
    for (const auto& kv : g["visual"]) {
        o << (first_link ? "" : ",") << "\"" << kv.first.as<std::string>() << "\":[";
        bool first_part = true;
        for (const auto& part : kv.second) {
            std::string file = part["mesh"].as<std::string>();
            file = file.substr(file.find_last_of('/') + 1);
            o << (first_part ? "" : ",") << "{\"mesh\":\"" << file << "\",\"color\":" << color(part["material"].as<std::string>()) << "}";
            first_part = false;
        }
        o << "]";
        first_link = false;
    }
    o << "},\"boxes\":[";
    bool first = true;
    for (const auto& e : g["electronics"]) {
        o << (first ? "" : ",") << "{\"name\":\"" << e["name"].as<std::string>() << "\",\"size\":[" << num(e["size"][0].as<double>()) << ","
          << num(e["size"][1].as<double>()) << "," << num(e["size"][2].as<double>()) << "],\"center\":[" << num(e["center"][0].as<double>()) << ","
          << num(e["center"][1].as<double>()) << "," << num(e["center"][2].as<double>()) << "],\"color\":" << color(e["material"].as<std::string>("pla")) << "}";
        first = false;
    }
    o << "]}";
    return o.str();
}

std::string result_json(const Scenario& s, const Result& r) {
    std::ostringstream o;
    o << "{\"pass\":" << (r.pass ? "true" : "false") << ",\"reasons\":[";
    for (size_t i = 0; i < r.reasons.size(); ++i) o << (i ? "," : "") << "\"" << r.reasons[i] << "\"";
    o << "],\"end_x\":" << num(r.end_x) << ",\"end_y\":" << num(r.end_y) << ",\"speed\":" << num(r.speed)
      << ",\"predicted_speed\":" << num(r.predicted_speed) << ",\"tilt_max_deg\":" << num(r.tilt_max_deg)
      << ",\"femur_peak\":" << num(r.femur_peak) << ",\"tibia_peak\":" << num(r.tibia_peak) << ",\"stall\":" << num(r.stall)
      << ",\"capped_fraction\":" << num(r.capped_fraction) << ",\"energy_j\":" << num(r.energy_j)
      << ",\"energy_dist_m\":" << num(r.energy_dist_m) << ",\"j_per_m\":" << num(r.energy_dist_m > 0.01 ? r.energy_j / r.energy_dist_m : 0)
      << ",\"wall_contacts\":" << r.wall_contacts << ",\"message\":\"" << json_escape(r.message) << "\",\"notes\":[";
    for (size_t i = 0; i < r.model_notes.size(); ++i) o << (i ? "," : "") << "\"" << json_escape(r.model_notes[i]) << "\"";
    o << "],\"text\":\"" << json_escape(describe(s, r)) << "\"}";
    return o.str();
}

}  // namespace hx
