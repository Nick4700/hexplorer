#include "gait.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hx {

Timing gait_timing(const RobotSpec& spec, const std::string& gait) {
    Timing t;
    if (gait == "tripod") {
        for (const Leg& l : spec.legs) t.offset.push_back(l.tripod_a ? 0.0 : 0.5);
        t.duty = 0.5;
    } else if (gait == "wave") {
        // One leg swings at a time: rear to front on the right side, then on the left side.
        const char* order[] = {"RR", "MR", "FR", "RL", "ML", "FL"};
        for (const Leg& l : spec.legs) {
            int rank = 0;
            for (int i = 0; i < 6; ++i) if (l.name == order[i]) rank = i;
            t.offset.push_back(std::fmod(std::fmod(-rank / 6.0, 1.0) + 1.0, 1.0));   // minus = swings in that order
        }
        t.duty = 5.0 / 6.0;
    } else {
        throw std::runtime_error("unknown gait '" + gait + "' (use tripod or wave)");
    }
    return t;
}

double body_speed(const RobotSpec& spec, const GaitSettings& g) {
    return g.step_length * g.speed / gait_timing(spec, g.name).duty;   // one step is covered while the foot is down
}

std::vector<LegTarget> leg_targets(const RobotSpec& spec, const GaitSettings& g, double phase, double scale) {
    const Timing tm = gait_timing(spec, g.name);
    const double height = g.femur_height > 0 ? g.femur_height : spec.nominal_height;
    const double length = g.step_length * scale, lift_max = g.step_height * scale, yaw_step = g.yaw_step * scale;
    std::vector<LegTarget> out;
    for (size_t i = 0; i < spec.legs.size(); ++i) {
        const int leg = static_cast<int>(i);
        const double ph = std::fmod(phase + tm.offset[i] + 1.0, 1.0);
        const Vec3 nom = spec.nominal_foot(leg, height);
        const double yaw = spec.legs[i].yaw;
        const double dx = std::cos(yaw), dy = -std::sin(yaw);        // robot forward, written in the leg frame

        double u, lift = 0;                                          // u: +0.5 (front) ... -0.5 (back) share of the step
        bool swing = ph >= tm.duty;
        if (!swing) {
            u = 0.5 - ph / tm.duty;                                  // stance: the foot slides backward in a line
        } else {
            const double t = (ph - tm.duty) / (1.0 - tm.duty);
            u = -0.5 * std::cos(M_PI * t);                           // swing: eased, zero speed at both ends
            lift = lift_max * std::pow(std::sin(M_PI * t), 1.5);
        }
        double x = nom.x + dx * length * u, y = nom.y + dy * length * u;
        if (yaw_step != 0) {                                         // turn: also move on an arc about the body centre
            const Vec3 b = spec.leg_to_body(leg, {x, y, 0});
            const double a = yaw_step * u, c = std::cos(a), s = std::sin(a);
            const Vec3 r = spec.body_to_leg(leg, {c * b.x - s * b.y, s * b.x + c * b.y, 0});
            x = r.x; y = r.y;
        }
        LegTarget t;
        t.leg = leg;
        t.foot = {x, y, nom.z + lift};
        t.swing = swing;
        if (auto q = spec.ik(leg, t.foot)) { t.q = *q; t.limit = spec.check_limits(*q, 5.0 * M_PI / 180.0); }
        else t.limit = -1;
        out.push_back(t);
    }
    return out;
}

}  // namespace hx
