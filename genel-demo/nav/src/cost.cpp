#include "cost.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace nav {

static EnergyModel from_node(const YAML::Node& y, const std::string& where) {
    auto need = [&](const char* key) {
        if (!y[key]) throw std::runtime_error(where + ": missing key '" + key + "'");
        return y[key];
    };
    EnergyModel m;
    m.flat_per_m = need("flat_per_m").as<double>();
    m.rough_factor = need("rough_factor").as<double>();
    m.climb_per_m = need("climb_per_m").as<double>();
    m.max_step_m = need("max_step_m").as<double>();
    m.max_slope_deg = need("max_slope_deg").as<double>();
    m.turn_per_deg = need("turn_per_deg").as<double>();
    for (const auto& p : need("slope_factor")) {
        if (!p.IsSequence() || p.size() != 2) throw std::runtime_error(where + ": slope_factor needs [degrees, factor] pairs");
        m.slope_factor.push_back({p[0].as<double>(), p[1].as<double>()});
    }
    if (m.slope_factor.empty()) throw std::runtime_error(where + ": slope_factor is empty");
    std::sort(m.slope_factor.begin(), m.slope_factor.end());
    return m;
}

EnergyModel EnergyModel::load(const std::string& path) { return from_node(YAML::LoadFile(path), path); }
EnergyModel EnergyModel::parse(const std::string& text) { return from_node(YAML::Load(text), "energy yaml"); }

double EnergyModel::slope_mult(double deg) const {
    deg = std::abs(deg);
    if (deg <= slope_factor.front().first) return slope_factor.front().second;
    for (size_t i = 1; i < slope_factor.size(); ++i) {
        if (deg <= slope_factor[i].first) {
            const auto& a = slope_factor[i - 1];
            const auto& b = slope_factor[i];
            return a.second + (b.second - a.second) * (deg - a.first) / (b.first - a.first);
        }
    }
    return slope_factor.back().second;
}

double EnergyModel::smallest_factor() const {
    double f = std::min(1.0, rough_factor);
    for (const auto& p : slope_factor) f = std::min(f, p.second);
    return f;
}

}  // namespace nav
