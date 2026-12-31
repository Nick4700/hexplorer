#include "lab.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>

#include "gait.hpp"

namespace hx {
namespace {

constexpr double kHold = 0.5;          // stand still first (s)
constexpr double kControlDt = 0.02;    // 50 Hz control, like the robot's motion core
constexpr double kWallThickness = 0.010, kWallHeight = 0.100;
constexpr double kFallTiltDeg = 45;

struct ModelDeleter { void operator()(mjModel* m) const { mj_deleteModel(m); } };
struct DataDeleter { void operator()(mjData* d) const { mj_deleteData(d); } };
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr = std::unique_ptr<mjData, DataDeleter>;

std::string slurp(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

std::string geom_xml(const Scenario& s) {
    std::ostringstream o;
    o.precision(9);
    const char* floor = "contype=\"1\" conaffinity=\"1\" friction=\"0.8 0.02 0.001\"";
    int i = 0;
    for (const Step& st : s.steps)          // a wide box starting at x and running on
        o << "<geom name=\"step_" << i++ << "\" type=\"box\" pos=\"" << st.x + 2.0 << " 0 " << st.height / 2
          << "\" size=\"2 1 " << st.height / 2 << "\" rgba=\"0.8 0.5 0.3 1\" " << floor << "/>";
    i = 0;
    for (const Ramp& r : s.ramps) {         // a long thin box tilted up; its low front edge touches the floor at x
        const double th = r.angle_deg * M_PI / 180, hl = 1.0, ht = 0.01;
        o << "<geom name=\"ramp_" << i++ << "\" type=\"box\" pos=\"" << r.x + hl * std::cos(th) + ht * std::sin(th)
          << " 0 " << hl * std::sin(th) - ht * std::cos(th) << "\" euler=\"0 " << -th << " 0\" size=\"" << hl
          << " 1 " << ht << "\" rgba=\"0.8 0.5 0.3 1\" " << floor << "/>";
    }
    i = 0;
    for (const Wall& w : s.walls) {         // a little longer than the segment so walls meeting at a corner leave no gap
        const double len = std::hypot(w[2] - w[0], w[3] - w[1]) + kWallThickness;
        o << "<geom name=\"wall_" << i++ << "\" type=\"box\" pos=\"" << (w[0] + w[2]) / 2 << " " << (w[1] + w[3]) / 2
          << " " << kWallHeight / 2 << "\" euler=\"0 0 " << std::atan2(w[3] - w[1], w[2] - w[0]) << "\" size=\""
          << len / 2 << " " << kWallThickness / 2 << " " << kWallHeight / 2 << "\" rgba=\"0.55 0.55 0.6 1\" " << floor << "/>";
    }
    return o.str();
}


bool differs(double a, double b) { return std::fabs(a - b) > 1e-9 * std::max(1.0, std::fabs(b)); }   // ignore rounding noise

std::string mm_or_si(double v) { char b[40]; std::snprintf(b, sizeof b, "%.6g", v); return b; }

// Make the model say what `want` says (geometry.yaml, plus any what-if), before it is compiled.
// Every number that the model file holds differently from `yaml` (geometry.yaml as it is on disk) is reported by its yaml name:
// that means the model file was generated from an older yaml. The Lab then follows the yaml, not the old model.
std::vector<std::string> sync_model(mjSpec* ms, const RobotSpec& want, const RobotSpec& yaml) {
    std::vector<std::string> notes;
    auto note = [&](const std::string& key, double was_in_yaml, double in_model) {
        // The model file stores 3 to 6 digits, so allow 0.02% before calling a number "different".
        if (std::fabs(was_in_yaml - in_model) <= 2e-4 * std::fabs(in_model) + 1e-9) return;
        const std::string line = key + ": yaml " + mm_or_si(was_in_yaml) + ", model file " + mm_or_si(in_model);
        if (std::find(notes.begin(), notes.end(), line) == notes.end()) notes.push_back(line);
    };
    // One number of the model: report it against the yaml, then set it to the wanted value.
    auto sync = [&](double& model_value, const std::string& key, double yaml_value, double wanted) {
        note(key, yaml_value, model_value);
        model_value = wanted;
    };
    auto body = [&](const std::string& n) { mjsBody* b = mjs_findBody(ms, n.c_str()); if (!b) throw std::runtime_error("model has no body " + n); return b; };
    auto elem = [&](mjtObj t, const std::string& n) { mjsElement* e = mjs_findElement(ms, t, n.c_str()); if (!e) throw std::runtime_error("model has no " + n); return e; };
    auto mass = [&](mjsBody* b, const std::string& key, double yaml_mass, double wanted) {
        note(key, yaml_mass, b->mass);
        const double ratio = wanted / b->mass;
        b->mass = wanted;
        if (!std::isnan(b->fullinertia[0])) for (double& v : b->fullinertia) v *= ratio;
        else for (double& v : b->inertia) v *= ratio;
    };
    const double damping = want.stall_torque / want.no_load_speed, yaml_damping = yaml.stall_torque / yaml.no_load_speed;
    const double lo[3] = {want.coxa_min, want.femur_min, want.tibia_min}, hi[3] = {want.coxa_max, want.femur_max, want.tibia_max};
    const double ylo[3] = {yaml.coxa_min, yaml.femur_min, yaml.tibia_min}, yhi[3] = {yaml.coxa_max, yaml.femur_max, yaml.tibia_max};
    const char* part[3] = {"_coxa", "_femur", "_tibia"};
    const char* jname[3] = {"coxa", "femur", "tibia"};
    mass(body("torso"), "links.torso.mass", yaml.mass_torso, want.mass_torso);
    for (size_t l = 0; l < want.legs.size(); ++l) {
        const Leg& leg = want.legs[l];
        const Leg& yleg = yaml.legs[l];
        const std::string n = leg.name;
        mjsBody* coxa = body(n + "_coxa");
        sync(coxa->pos[0], "legs." + n + ".hip_xy[0]", yleg.hip_x, leg.hip_x);
        sync(coxa->pos[1], "legs." + n + ".hip_xy[1]", yleg.hip_y, leg.hip_y);
        if (coxa->alt.type == mjORIENTATION_EULER) sync(coxa->alt.euler[2], "legs." + n + ".yaw", yleg.yaw, leg.yaw);
        mjsBody* femur = body(n + "_femur");
        sync(femur->pos[0], "leg_chain.femur_axis_offset_x", yaml.femur_axis_x, want.femur_axis_x);
        sync(femur->pos[2], "leg_chain.femur_axis_offset_z", yaml.femur_axis_z, want.femur_axis_z);
        mjsBody* tibia = body(n + "_tibia");
        sync(tibia->pos[0], "leg_chain.femur_length", yaml.femur_len, want.femur_len);
        // The foot: tip site at -tibia_length, ball (radius) sitting on the tip, shin ending the yaml's distance above the ball's centre.
        mjsSite* tip = mjs_asSite(elem(mjOBJ_SITE, n + "_foot_tip"));
        double tibia_len_in_model = -tip->pos[2];
        sync(tibia_len_in_model, "leg_chain.tibia_length", yaml.tibia_len, want.tibia_len);
        tip->pos[2] = -want.tibia_len;
        mjsGeom* foot = mjs_asGeom(elem(mjOBJ_GEOM, n + "_foot"));
        sync(foot->size[0], "leg_chain.foot_radius", yaml.foot_radius, want.foot_radius);
        const double centre = -want.tibia_len + want.foot_radius;
        foot->pos[2] = centre;
        mjs_asSite(elem(mjOBJ_SITE, n + "_foot_touch"))->pos[2] = centre;
        mjsGeom* shin = mjs_asGeom(elem(mjOBJ_GEOM, n + "_shin"));
        shin->fromto[2] = want.shin_from_z;
        shin->fromto[5] = centre + (want.shin_to_z - want.foot_center_z);
        mass(coxa, "links.coxa.mass", yaml.mass_coxa, want.mass_coxa);
        mass(femur, "links.femur.mass", yaml.mass_femur, want.mass_femur);
        mass(tibia, "links.tibia.mass", yaml.mass_tibia, want.mass_tibia);
        for (int p = 0; p < 3; ++p) {
            mjsJoint* j = mjs_asJoint(elem(mjOBJ_JOINT, n + part[p]));
            sync(j->range[0], std::string("joint_limits.") + jname[p] + ".min", ylo[p], lo[p]);
            sync(j->range[1], std::string("joint_limits.") + jname[p] + ".max", yhi[p], hi[p]);
            sync(j->damping[0], "servo_model_sim.damping (= stall_torque / no_load_speed)", yaml_damping, damping);
            sync(j->armature, "servo_model_sim.armature", yaml.servo_armature, want.servo_armature);
            mjsActuator* a = mjs_asActuator(elem(mjOBJ_ACTUATOR, n + part[p]));
            sync(a->gainprm[0], "servo_model_sim.kp", yaml.servo_kp, want.servo_kp);
            a->biasprm[1] = -want.servo_kp;
            double stall_in_model = a->forcerange[1];
            sync(stall_in_model, "servo.stall_torque", yaml.stall_torque, want.stall_torque);
            a->forcerange[0] = -want.stall_torque; a->forcerange[1] = want.stall_torque;
        }
    }
    return notes;
}

ModelPtr build_model(const LabFiles& files, const Scenario& s, const RobotSpec& robot, const RobotSpec& file_robot,
                     std::vector<std::string>* notes) {
    std::string xml = slurp(files.model_xml);
    const std::string dir = files.model_xml.substr(0, files.model_xml.find_last_of('/') + 1) + "meshes";
    const std::string key = "meshdir=\"meshes\"";
    if (auto p = xml.find(key); p != std::string::npos) xml.replace(p, key.size(), "meshdir=\"" + dir + "\"");
    if (auto p = xml.find("</worldbody>"); p != std::string::npos) xml.insert(p, geom_xml(s));
    char err[1000] = "";
    mjSpec* spec = mj_parseXMLString(xml.c_str(), nullptr, err, sizeof err);
    if (!spec) throw std::runtime_error(std::string("model xml: ") + err);
    try { auto n = sync_model(spec, robot, file_robot); if (notes) *notes = n; } catch (...) { mj_deleteSpec(spec); throw; }
    ModelPtr m(mj_compile(spec, nullptr));
    if (!m) { std::string e = mjs_getError(spec); mj_deleteSpec(spec); throw std::runtime_error("model compile: " + e); }
    mj_deleteSpec(spec);
    return m;
}

// Robot and terrain numbers that the scenario overrides, applied to the compiled model.
void apply_overrides(mjModel* m, const Scenario& s, int torso) {
    if (s.friction >= 0)
        for (int g = 0; g < m->ngeom; ++g) m->geom_friction[3 * g] = s.friction;
    if (s.mass_scale != 1.0)
        for (int b = 1; b < m->nbody; ++b) {
            m->body_mass[b] *= s.mass_scale;
            for (int k = 0; k < 3; ++k) m->body_inertia[3 * b + k] *= s.mass_scale;
        }
    if (s.payload_kg > 0) {                   // extra mass on the torso; its inertia grows by the same ratio
        const double r = (m->body_mass[torso] + s.payload_kg) / m->body_mass[torso];
        m->body_mass[torso] *= r;
        for (int k = 0; k < 3; ++k) m->body_inertia[3 * torso + k] *= r;
    }
    if (s.stall_torque > 0)
        for (int a = 0; a < m->nu; ++a) {
            m->actuator_forcerange[2 * a] = -s.stall_torque;
            m->actuator_forcerange[2 * a + 1] = s.stall_torque;
            m->actuator_forcelimited[a] = 1;
        }
}

int id_of(const mjModel* m, int type, const std::string& name) {
    int id = mj_name2id(m, type, name.c_str());
    if (id < 0) throw std::runtime_error("model has no " + name);
    return id;
}

}  // namespace

Result run(const RobotSpec& spec, const LabFiles& files, const Scenario& s, Trace* trace) {
    Result r;
    try {
        const RobotSpec file_robot = RobotSpec::load(files.geometry_yaml);     // what the model file was made from
        ModelPtr m = build_model(files, s, spec, file_robot, &r.model_notes);
        const int torso = id_of(m.get(), mjOBJ_BODY, "torso");
        apply_overrides(m.get(), s, torso);
        DataPtr d(mj_makeData(m.get()));
        mj_setConst(m.get(), d.get());

        const double height = s.gait.femur_height > 0 ? s.gait.femur_height : spec.nominal_height;
        std::vector<int> qadr(spec.legs.size() * 3), act(spec.legs.size() * 3);
        std::vector<int> femur_act, tibia_act;
        std::vector<int> body_ids;      // per leg: coxa, femur, tibia body, then the foot tip site
        std::vector<int> tip_ids;
        if (trace) trace->legs.clear();
        const char* parts[] = {"coxa", "femur", "tibia"};
        for (size_t l = 0; l < spec.legs.size(); ++l)
            for (int p = 0; p < 3; ++p) {
                const std::string n = spec.legs[l].name + "_" + parts[p];
                qadr[3 * l + p] = m->jnt_qposadr[id_of(m.get(), mjOBJ_JOINT, n)];
                act[3 * l + p] = id_of(m.get(), mjOBJ_ACTUATOR, n);
                if (p == 1) femur_act.push_back(act[3 * l + p]);
                if (p == 2) tibia_act.push_back(act[3 * l + p]);
            }

        if (trace)
            for (const Leg& leg : spec.legs) {
                trace->legs.push_back(leg.name);
                for (const char* part : parts) body_ids.push_back(id_of(m.get(), mjOBJ_BODY, leg.name + "_" + part));
                tip_ids.push_back(id_of(m.get(), mjOBJ_SITE, leg.name + "_foot_tip"));
            }

        // Start standing: torso at the right height, joints and servo targets at the standing pose.
        mj_resetData(m.get(), d.get());
        d->qpos[0] = 0; d->qpos[1] = 0; d->qpos[2] = height - spec.femur_axis_z;
        d->qpos[3] = 1; d->qpos[4] = d->qpos[5] = d->qpos[6] = 0;
        auto command = [&](const std::vector<LegTarget>& t, bool also_pose) {
            for (const LegTarget& lt : t) {
                if (lt.limit == -1) continue;
                const double q[3] = {lt.q.q1, lt.q.q2, lt.q.q3};
                for (int p = 0; p < 3; ++p) {
                    d->ctrl[act[3 * lt.leg + p]] = q[p];
                    if (also_pose) d->qpos[qadr[3 * lt.leg + p]] = q[p];
                }
            }
        };
        GaitSettings stand = s.gait;
        command(leg_targets(spec, stand, 0.0, 0.0), true);
        mj_forward(m.get(), d.get());

        std::vector<int> wall_ids;
        for (size_t i = 0; i < s.walls.size(); ++i) wall_ids.push_back(mj_name2id(m.get(), mjOBJ_GEOM, ("wall_" + std::to_string(i)).c_str()));

        const double stall = s.stall_torque > 0 ? s.stall_torque : spec.stall_torque;
        const int sub = static_cast<int>(std::lround(kControlDt / m->opt.timestep));
        struct Sample { double t, x, y, z, yaw, tilt; };
        std::vector<Sample> log;
        std::vector<char> capped;
        std::vector<double> femur_peak_log, tibia_peak_log;
        std::vector<double> energy_log;       // servo work during each control tick (J)
        double tick_energy = 0;
        double phase = 0, t = 0;
        r.stall = stall;
        r.predicted_speed = body_speed(spec, s.gait);

        while (t < s.seconds) {
            const double walk_t = t - kHold;
            double scale = 0;
            if (walk_t >= 0) {
                phase = std::fmod(phase + s.gait.speed * kControlDt, 1.0);
                scale = std::min(1.0, walk_t * s.gait.speed);       // one gait cycle to reach full step size
            }
            auto targets = leg_targets(spec, s.gait, phase, scale);
            for (const LegTarget& lt : targets) if (lt.limit != 0) { ++r.bad_poses; break; }
            command(targets, false);
            for (int i = 0; i < sub; ++i) {
                mj_step(m.get(), d.get());
                for (int a = 0; a < m->nu; ++a) tick_energy += std::fabs(d->actuator_force[a] * d->actuator_velocity[a]) * m->opt.timestep;
                for (int w : wall_ids)
                    for (int c = 0; c < d->ncon; ++c)
                        if (d->contact[c].geom1 == w || d->contact[c].geom2 == w) ++r.wall_contacts;
            }
            t += kControlDt;
            for (int i = 0; i < m->nq; ++i)
                if (!std::isfinite(d->qpos[i])) { r.reasons.push_back("blew_up"); r.end_x = std::nan(""); goto done; }
            {
                const mjtNum* R = d->xmat + 9 * torso;
                const double tilt = std::acos(std::max(-1.0, std::min(1.0, R[8]))) * 180 / M_PI;
                log.push_back({t, d->xpos[3 * torso], d->xpos[3 * torso + 1], d->xpos[3 * torso + 2], std::atan2(R[3], R[0]) * 180 / M_PI, tilt});
                double fp = 0, tp = 0, any = 0;
                for (int a : femur_act) fp = std::max(fp, std::fabs(d->actuator_force[a]));
                for (int a : tibia_act) tp = std::max(tp, std::fabs(d->actuator_force[a]));
                for (int a = 0; a < m->nu; ++a) any = std::max(any, std::fabs(d->actuator_force[a]));
                femur_peak_log.push_back(fp);
                energy_log.push_back(tick_energy);
                tick_energy = 0;
                tibia_peak_log.push_back(tp);
                capped.push_back(any >= 0.999 * stall);
                if (tilt > kFallTiltDeg && r.fell_at < 0) r.fell_at = t;
                if (trace) {
                    const double energy_so_far = (trace->energy.empty() ? 0.0 : trace->energy.back()) + energy_log.back();
                    trace->t.push_back(t);
                    trace->phase.push_back(phase);
                    trace->body.push_back({d->xpos[3 * torso], d->xpos[3 * torso + 1], d->xpos[3 * torso + 2]});
                    trace->rpy.push_back({std::atan2(R[7], R[8]) * 180 / M_PI, -std::asin(std::max(-1.0, std::min(1.0, R[6]))) * 180 / M_PI,
                                          std::atan2(R[3], R[0]) * 180 / M_PI});
                    trace->energy.push_back(energy_so_far);
                    std::vector<double> q, tq, pts;
                    for (size_t l = 0; l < spec.legs.size(); ++l) {
                        for (int p = 0; p < 3; ++p) {
                            q.push_back(d->qpos[qadr[3 * l + p]] * 180 / M_PI);
                            tq.push_back(d->actuator_force[act[3 * l + p]]);
                            for (int k = 0; k < 3; ++k) pts.push_back(d->xpos[3 * body_ids[3 * l + p] + k]);
                        }
                        for (int k = 0; k < 3; ++k) pts.push_back(d->site_xpos[3 * tip_ids[l] + k]);
                    }
                    std::vector<double> pose;
                    auto add_body = [&](int b) {
                        for (int k = 0; k < 3; ++k) pose.push_back(d->xpos[3 * b + k]);
                        for (int k = 0; k < 4; ++k) pose.push_back(d->xquat[4 * b + k]);
                    };
                    add_body(torso);
                    for (int b : body_ids) add_body(b);
                    trace->poses.push_back(pose);
                    trace->joints.push_back(q);
                    trace->torque.push_back(tq);
                    trace->points.push_back(pts);
                }
            }
        }
    done:
        if (log.empty()) return r;
        r.end_x = log.back().x; r.end_y = log.back().y; r.end_yaw_deg = log.back().yaw;

        // Measure speed over whole gait cycles after the first cycle and a half has settled.
        const double cycle = 1.0 / std::max(1e-9, s.gait.speed);
        const double t0 = kHold + 1.5 * cycle;
        const int cycles = static_cast<int>((s.seconds - t0) / cycle);
        size_t i0 = 0, i1 = log.size() - 1;
        if (cycles >= 1) {
            const double t1 = t0 + cycles * cycle;
            while (i0 + 1 < log.size() && log[i0].t < t0) ++i0;
            i1 = i0;
            while (i1 + 1 < log.size() && log[i1].t < t1) ++i1;
        } else {
            i0 = log.size() / 2;
        }
        const Sample &a = log[i0], &b = log[i1];
        const double span = b.t - a.t, yaw0 = a.yaw * M_PI / 180;
        r.speed = span > 0 ? ((b.x - a.x) * std::cos(yaw0) + (b.y - a.y) * std::sin(yaw0)) / span : 0;
        for (size_t i = i0; i <= i1; ++i) {
            r.tilt_max_deg = std::max(r.tilt_max_deg, log[i].tilt);
            r.femur_peak = std::max(r.femur_peak, femur_peak_log[i]);
            r.tibia_peak = std::max(r.tibia_peak, tibia_peak_log[i]);
        }
        {   // Energy window: from measure_from_x to the end, or else the same steady window as the speed.
            size_t j0 = i0, j1 = i1;
            if (s.measure_from_x > -1e8) {
                j0 = 0;
                while (j0 + 1 < log.size() && log[j0].x < s.measure_from_x) ++j0;
                j1 = log.size() - 1;
            }
            if (j1 > j0 && (s.measure_from_x < -1e8 || log[j0].x >= s.measure_from_x)) {
                for (size_t k = j0 + 1; k <= j1; ++k) r.energy_j += energy_log[k];
                r.energy_dist_m = std::hypot(log[j1].x - log[j0].x, log[j1].y - log[j0].y);
                r.energy_dz_m = log[j1].z - log[j0].z;
                r.energy_yaw_deg = log[j1].yaw - log[j0].yaw;
            }
        }
        r.capped_fraction = static_cast<double>(std::count(capped.begin() + i0, capped.begin() + i1 + 1, 1)) / (i1 - i0 + 1);

        // Name what went wrong. A scenario can have several reasons.
        auto fail = [&](const char* why) { r.reasons.push_back(why); };
        if (r.fell_at >= 0) fail("flipped");
        if (r.bad_poses > 0) fail("joint_limit");
        if (r.capped_fraction > 0.30) fail("torque_limit");
        if (s.max_wall_contacts >= 0 && r.wall_contacts > s.max_wall_contacts) fail("wall_hit");
        if (r.end_x < s.min_forward_m && r.fell_at < 0) fail(std::fabs(r.end_x) < 0.25 * std::fabs(r.predicted_speed) * (s.seconds - kHold) ? "stuck" : "too_slow");
        if (r.tilt_max_deg > s.max_tilt_deg && r.fell_at < 0) fail("tilted");
        if (s.min_speed_ratio > 0 && r.predicted_speed != 0 && r.fell_at < 0 &&
            r.speed / r.predicted_speed < s.min_speed_ratio &&
            std::find(r.reasons.begin(), r.reasons.end(), "too_slow") == r.reasons.end() &&
            std::find(r.reasons.begin(), r.reasons.end(), "stuck") == r.reasons.end())
            fail("too_slow");
    } catch (const std::exception& e) {
        r.reasons.push_back("model_error");
        r.message = e.what();
    }
    r.pass = r.reasons.empty();
    return r;
}

std::vector<std::string> model_mismatches(const LabFiles& files) {
    const RobotSpec yaml = RobotSpec::load(files.geometry_yaml);
    std::string xml = slurp(files.model_xml);
    const std::string dir = files.model_xml.substr(0, files.model_xml.find_last_of('/') + 1) + "meshes";
    const std::string key = "meshdir=\"meshes\"";
    if (auto p = xml.find(key); p != std::string::npos) xml.replace(p, key.size(), "meshdir=\"" + dir + "\"");
    char err[1000] = "";
    mjSpec* ms = mj_parseXMLString(xml.c_str(), nullptr, err, sizeof err);
    if (!ms) throw std::runtime_error(std::string("model xml: ") + err);
    std::vector<std::string> notes;
    try { notes = sync_model(ms, yaml, yaml); } catch (...) { mj_deleteSpec(ms); throw; }
    mj_deleteSpec(ms);
    return notes;
}

Result run_scenario(const LabFiles& files, const Scenario& s, Trace* trace) {
    return run(RobotSpec::load(files.geometry_yaml, s.design), files, s, trace);
}

std::string describe(const Scenario& s, const Result& r) {
    char buf[600];
    std::string out = "scenario " + s.name + ": " + (r.pass ? "PASS" : "FAIL");
    for (size_t i = 0; i < r.reasons.size(); ++i) out += (i ? ", " : "  (") + r.reasons[i];
    if (!r.reasons.empty()) out += ")";
    if (!r.message.empty()) out += "\n  " + r.message;
    std::snprintf(buf, sizeof buf,
                  "\n  end position  x %.3f m, y %.3f m, turned %.1f deg"
                  "\n  speed         %.1f mm/s (gait maths predicts %.1f mm/s)"
                  "\n  body tilt     up to %.1f deg%s"
                  "\n  servo torque  femur peak %.3f N*m, tibia peak %.3f N*m, stall %.3f N*m, at the cap %.0f%% of the time"
                  "\n  servo work    %.2f J over %.3f m = %.2f J/m (height gained %.0f mm)"
                  "\n  poses outside the yaml limits: %d, wall contacts: %d",
                  r.end_x, r.end_y, r.end_yaw_deg, r.speed * 1000, r.predicted_speed * 1000, r.tilt_max_deg,
                  r.fell_at >= 0 ? " (fell over)" : "", r.femur_peak, r.tibia_peak, r.stall, 100 * r.capped_fraction,
                  r.energy_j, r.energy_dist_m, r.energy_dist_m > 0.01 ? r.energy_j / r.energy_dist_m : 0.0, r.energy_dz_m * 1000,
                  r.bad_poses, r.wall_contacts);
    return out + buf;
}

}  // namespace hx
