// SARX-3 gate tests: continuous capability model and torque-limited motors.
// Every capability change below is produced by damaging the body (bond
// surgery, crush, cut, bullet); nothing sets a capability directly.

#include "sarx/scenario.hpp"
#include "sarx_test.hpp"

#include <algorithm>
#include <cmath>
#include <map>

using namespace sarx;
using sarx_test::check;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 1.0 / 60.0;

struct World {
    AnatomySchema schema;
    BoundAnatomy bound;
    explicit World(const std::string& rel, double voxel = 0.0) {
        schema = load_anatomy_schema(sarx_test::root() + rel);
        if (voxel > 0.0) schema.voxel_size = voxel;
        bound = bind_rig_anatomy(load_schema_rig(schema), schema);
    }
};

Json damage_json(const std::string& text) { return Json::parse(text); }

std::map<std::string, double> capacities(const CapabilitySnapshot& s) {
    std::map<std::string, double> out;
    for (const auto& a : s.actuators) out[a.name] = a.capacity;
    return out;
}

// ---- S3-A ---------------------------------------------------------------------
void test_unit_model(const World& w) {
    AnatomicalRuntime rest(w.bound);
    const CapabilityModel model(w.bound, rest);
    const CapabilitySnapshot intact = model.evaluate(rest);
    check(intact.complete, "intact snapshot is complete");
    std::size_t modelled = 0, unknown = 0;
    for (const auto& a : intact.actuators) {
        if (a.status == CapabilityStatus::Unknown) {
            ++unknown;
            check(a.capacity == 0.0 && a.available_torque == 0.0 && !a.reason.empty(), a.name + ": an unmodelled actuator fails closed with a reason");
            check(intact.torque_limit(a.dof, a.direction) == 0.0, a.name + ": Unknown grants no torque");
        } else {
            ++modelled;
            check(a.status == CapabilityStatus::Viable && std::abs(a.capacity - 1.0) < 1e-12, a.name + ": intact actuator has capacity 1");
            check(std::abs(a.available_torque - a.nominal_torque) < 1e-9, a.name + ": intact torque equals the authored nominal torque");
        }
    }
    std::printf("S3-A intact   %zu modelled actuators at capacity 1.00, %zu Unknown (fail closed) at h=%.3f\n", modelled, unknown, w.schema.voxel_size);
    check(modelled >= 30, "most actuators are modelled at the default resolution");
    for (const auto& c : intact.chains) check(c.status == CapabilityStatus::Viable, c.name + ": intact chain is viable");
    check(intact.find_action("walk") && intact.find_action("walk")->status == CapabilityStatus::Viable, "intact walk action is viable");

    // Fail-closed contract for missing data.
    const CapabilitySnapshot empty;
    check(!empty.complete && empty.torque_limit(0, +1) == 0.0 && empty.torque_limit(3, -1) == 0.0, "an incomplete snapshot grants no torque");
    check(intact.torque_limit(-1, +1) == 0.0 && intact.torque_limit(9999, +1) == 0.0, "unknown DOF ids grant no torque");
    check(intact.find_actuator("no_such_actuator") == nullptr && intact.find_chain("no_such_chain") == nullptr && intact.find_action("fly") == nullptr,
          "unknown names are not found (no default-capable entry)");

    // Exact graded load-path loss on the knee extensor: part k of the N bonds
    // that carry load across one slice of the muscle.
    const std::string name = w.schema.name == "quaternius_humanoid" ? "left_knee_flexion-" : "knee_L_bend-";
    const std::string antagonist = w.schema.name == "quaternius_humanoid" ? "left_knee_flexion+" : "knee_L_bend+";
    const int act = model.find_actuator(name);
    check(act >= 0, name + " exists");
    std::size_t boundary = 0, most = 0;
    for (std::size_t b = 0; b < model.actuator_boundaries(static_cast<std::size_t>(act)); ++b)
        if (model.actuator_boundary_bonds(static_cast<std::size_t>(act), b).size() > most) { most = model.actuator_boundary_bonds(static_cast<std::size_t>(act), b).size(); boundary = b; }
    const std::vector<std::uint32_t> bonds = model.actuator_boundary_bonds(static_cast<std::size_t>(act), boundary);
    check(bonds.size() >= 6, name + ": the load path has enough bonds for graded tests");
    const CapabilityThresholds th = model.thresholds();
    double previous = 1.0;
    for (const double fraction : {0.25, 0.50, 0.75, 1.00}) {
        AnatomicalRuntime rt(w.bound);
        const auto cut = static_cast<std::size_t>(std::llround(fraction * static_cast<double>(bonds.size())));
        for (std::size_t i = 0; i < cut; ++i) rt.body_mut().damage_bond(bonds[i], 1.0e9);
        rt.step(kDt);
        const CapabilitySnapshot s = model.evaluate(rt);
        const ActuatorState* a = s.find_actuator(name);
        const ActuatorState* anta = s.find_actuator(antagonist);
        const double expect = 1.0 - static_cast<double>(cut) / static_cast<double>(bonds.size());
        std::printf("S3-A graded   %s: %zu/%zu load bonds parted -> capacity %.3f (expected %.3f) %-8s integrity %.2f connected %zu/%zu | %s capacity %.2f\n", name.c_str(), cut,
                    bonds.size(), a->capacity, expect, capability_status_name(a->status), a->f_integrity, a->connected_voxels, a->rest_voxels, antagonist.c_str(), anta->capacity);
        check(std::abs(a->capacity - expect) < 1e-9, name + ": capacity equals the surviving load-path fraction");
        check(std::abs(a->available_torque - a->nominal_torque * expect) < 1e-6, name + ": available torque = nominal x capacity");
        check(a->capacity <= previous + 1e-12, name + ": capacity is monotone in damage");
        const CapabilityStatus want = expect < th.invalid ? CapabilityStatus::Invalid : expect < th.viable ? CapabilityStatus::Degraded : CapabilityStatus::Viable;
        check(a->status == want, name + ": status follows the documented thresholds");
        check(std::abs(anta->capacity - 1.0) < 1e-12, antagonist + ": the opposing actuator is unaffected (agonist/antagonist are separate)");
        if (fraction == 1.00) {
            // Disconnected load path with most of the muscle volume still present.
            check(a->capacity == 0.0 && a->status == CapabilityStatus::Invalid, name + ": a severed load path gives zero capacity");
            check(a->f_integrity > 0.8, name + ": ... although over 80% of the muscle bonds remain (bottleneck, not volume)");
            check(a->reason.find("load path") != std::string::npos, name + ": the reason names the load path");
        }
        previous = a->capacity;
    }
    // Hit-point weighting: half-damaging every bond of the slice halves capacity.
    {
        AnatomicalRuntime rt(w.bound);
        for (const auto b : bonds) rt.body_mut().damage_bond(b, 0.5 * static_cast<double>(rt.body().bond_max_hp(b)));
        rt.step(kDt);
        const CapabilitySnapshot hp_snapshot = model.evaluate(rt);
        const ActuatorState* a = hp_snapshot.find_actuator(name);
        std::printf("S3-A hp       %s: every load bond at 50%% hit points -> capacity %.3f\n", name.c_str(), a->capacity);
        check(std::abs(a->capacity - 0.5) < 0.02, name + ": partially damaged tissue transmits proportionally less");
    }
    // Complete failure of the lever: severed limb.
    {
        AnatomicalRuntime rt(w.bound);
        const std::string knee = w.schema.name == "quaternius_humanoid" ? "left_knee" : "knee_L";
        rt.apply_damage(Scenario::make_damage(damage_json("{\"type\":\"sever\",\"articulation\":\"" + knee + "\",\"along\":-0.5,\"radius\":0.16}"), w.bound, {}));
        rt.step(kDt);
        const CapabilitySnapshot s = model.evaluate(rt);
        const ChainCapability& leg = s.chains[0];
        std::printf("S3-A severed  %s: %s reach %.2f effector %.0f%% | walk %s | stand %s\n", leg.name.c_str(), capability_status_name(leg.status), leg.reach,
                    100 * leg.effector_fraction, capability_status_name(s.find_action("walk")->status), capability_status_name(s.find_action("stand")->status));
        check(leg.status == CapabilityStatus::Invalid && leg.reach == 0.0, "a severed leg chain is Invalid with zero reach");
        check(s.find_actuator(name)->capacity == 0.0 && s.find_actuator(antagonist)->capacity == 0.0, "actuators of a disconnected segment have zero authority");
        check(s.find_action("walk")->status == CapabilityStatus::Invalid, "walk is Invalid without a leg");
        check(s.chains[1].status == CapabilityStatus::Viable, "the other leg is untouched");
        check(s.attached_mass < intact.attached_mass - 3.0, "attached mass drops by the lost limb");
    }
}

// ---- S3-B ---------------------------------------------------------------------
void test_same_command_graded(const World& w) {
    std::printf("S3-B command: raise both arms to horizontal holding 10 kg in each hand; left deltoid crushed with increasing energy\n");
    std::printf("S3-B   energy  capacity  budget[Nm]  peak|tau|  load@end  final[deg]  error[deg]  right_final[deg]  left_elbow[deg]\n");
    std::vector<double> finals, caps;
    for (const double energy : {0.0, 60.0, 120.0, 180.0, 260.0, 400.0}) {
        AnatomicalRuntime rt(w.bound);
        const CapabilityModel model(w.bound, rt);
        MotorSkeleton motor(w.bound, model, rt);
        const int dl = motor.find_dof("left_shoulder_elevation"), dr = motor.find_dof("right_shoulder_elevation"), el = motor.find_dof("left_elbow_flexion");
        std::vector<double> start(motor.dof_count(), 0.0);
        start[static_cast<std::size_t>(dl)] = start[static_cast<std::size_t>(dr)] = -72.0 * kPi / 180.0;
        motor.snap(start);
        if (energy > 0.0) {
            char spec[256];
            std::snprintf(spec, sizeof spec, "{\"type\":\"crush\",\"articulation\":\"left_shoulder\",\"along\":0.05,\"offset\":[0,0.05,0],\"radius\":0.07,\"energy\":%g}", energy);
            rt.set_pose(motor.joint_transforms());
            rt.snap_to_pose();
            rt.apply_damage(Scenario::make_damage(damage_json(spec), w.bound, motor.joint_transforms()));
            rt.step(kDt);
        }
        const CapabilitySnapshot snap = model.evaluate(rt);
        motor.set_capability(snap, rt);
        for (int c = 0; c < static_cast<int>(motor.chain_count()); ++c)
            if (motor.chain_type(c) == "arm") motor.set_payload(c, 10.0);
        motor.set_target(dl, 0.0);
        motor.set_target(dr, 0.0);
        double peak = 0.0;
        bool within = true;
        for (int f = 0; f < 240; ++f) {
            motor.step(kDt);
            peak = std::max(peak, std::abs(motor.dof(dl).torque));
            for (int d = 0; d < static_cast<int>(motor.dof_count()); ++d)
                within = within && motor.dof(d).torque <= motor.dof(d).limit_positive + 1e-9 && motor.dof(d).torque >= -motor.dof(d).limit_negative - 1e-9;
        }
        const double cap = snap.find_actuator("left_shoulder_elevation+")->capacity;
        const double final_deg = motor.dof(dl).angle * 180.0 / kPi, right_deg = motor.dof(dr).angle * 180.0 / kPi;
        std::printf("S3-B   %6.0f  %8.3f  %10.1f  %9.1f  %8.1f  %10.2f  %10.2f  %16.2f  %15.2f\n", energy, cap, motor.dof(dl).limit_positive, peak, motor.dof(dl).load, final_deg,
                    -final_deg, right_deg, motor.dof(el).angle * 180.0 / kPi);
        check(within, "motor torque stays inside the directional budget at energy " + std::to_string(energy));
        check(std::abs(right_deg) < 2.0, "the intact right shoulder completes the same command (energy " + std::to_string(energy) + ")");
        finals.push_back(final_deg);
        caps.push_back(cap);
    }
    check(std::abs(finals.front()) < 2.0, "the intact left shoulder reaches the commanded angle");
    bool monotone_cap = true, monotone_angle = true;
    for (std::size_t i = 1; i < finals.size(); ++i) {
        monotone_cap = monotone_cap && caps[i] <= caps[i - 1] + 1e-9;
        monotone_angle = monotone_angle && finals[i] <= finals[i - 1] + 0.5;
    }
    check(monotone_cap, "capacity does not rise with injury energy");
    check(monotone_angle, "realised arm elevation does not improve with injury");
    std::size_t distinct = 0;
    for (std::size_t i = 1; i < finals.size(); ++i) distinct += finals[i] < finals[i - 1] - 2.0 ? 1 : 0;
    check(distinct >= 2, "at least two injury grades give measurably different realised motion (>2 deg apart)");
    check(finals.back() < finals.front() - 20.0, "the worst injury leaves the arm far below the commanded pose");
}

// ---- S3-C ---------------------------------------------------------------------
void test_location_and_material(const World& w) {
    struct Site { const char* label; const char* spec; };
    const Site sites[] = {
        {"thigh front (crush)", "{\"type\":\"crush\",\"articulation\":\"left_knee\",\"along\":-0.5,\"offset\":[0,0,0.05],\"radius\":0.07,\"energy\":500}"},
        {"thigh back  (crush)", "{\"type\":\"crush\",\"articulation\":\"left_knee\",\"along\":-0.5,\"offset\":[0,0,-0.05],\"radius\":0.07,\"energy\":500}"},
        {"shin front  (crush)", "{\"type\":\"crush\",\"articulation\":\"left_knee\",\"along\":0.5,\"offset\":[0,0,0.04],\"radius\":0.07,\"energy\":500}"},
        {"upper arm   (crush)", "{\"type\":\"crush\",\"articulation\":\"left_elbow\",\"along\":-0.5,\"offset\":[0,0,0.03],\"radius\":0.07,\"energy\":500}"},
        {"thigh muscle (bullet)", "{\"type\":\"bullet\",\"articulation\":\"left_knee\",\"along\":-0.5,\"offset\":[0.05,0,0.03],\"direction\":[0,0,-1]}"},
        {"femur       (bullet)", "{\"type\":\"bullet\",\"articulation\":\"left_knee\",\"along\":-0.5,\"offset\":[0,0,0],\"direction\":[0,0,-1]}"},
    };
    std::vector<std::map<std::string, double>> loss;
    std::vector<AnatomyDamageResult> results;
    std::printf("S3-C same impact, different site/material (capability read back through evaluate() only)\n");
    for (const Site& site : sites) {
        AnatomicalRuntime rt(w.bound);
        const CapabilityModel model(w.bound, rt);
        const auto before = capacities(model.evaluate(rt));
        results.push_back(rt.apply_damage(Scenario::make_damage(damage_json(site.spec), w.bound, {})));
        rt.step(kDt);
        const CapabilitySnapshot s = model.evaluate(rt);
        std::map<std::string, double> d;
        std::string changed;
        for (const auto& kv : capacities(s)) {
            const double drop = before.at(kv.first) - kv.second;
            check(drop >= -1e-12, std::string(site.label) + ": no actuator gains capacity from damage (" + kv.first + ")");
            if (drop > 0.02) {
                d[kv.first] = drop;
                char b[64];
                std::snprintf(b, sizeof b, " %s -%.2f", kv.first.c_str(), drop);
                changed += b;
            }
        }
        const auto& r = results.back();
        std::printf("S3-C   %-22s muscle=%3zu tendon=%2zu bone=%3zu skin=%3zu parted | support L leg %.2f |%s\n", site.label, r.parted_by_tissue[static_cast<std::size_t>(Tissue::Muscle)],
                    r.parted_by_tissue[static_cast<std::size_t>(Tissue::Tendon)], r.parted_by_tissue[static_cast<std::size_t>(Tissue::Bone)],
                    r.parted_by_tissue[static_cast<std::size_t>(Tissue::Skin)], s.chains[0].support_capacity, changed.empty() ? " (no actuator change > 0.02)" : changed.c_str());
        loss.push_back(d);
    }
    auto drop = [&](std::size_t i, const char* n) { const auto it = loss[i].find(n); return it == loss[i].end() ? 0.0 : it->second; };
    check(drop(0, "left_knee_flexion-") > drop(0, "left_knee_flexion+") + 0.1, "a blow to the front of the thigh costs the knee extensor more than the flexor");
    check(drop(1, "left_knee_flexion+") > drop(1, "left_knee_flexion-") + 0.1, "the same blow to the back of the thigh costs the flexor more than the extensor");
    check(drop(3, "left_knee_flexion-") == 0.0 && drop(3, "left_knee_flexion+") == 0.0, "a blow to the arm does not change leg actuators");
    check(drop(0, "left_elbow_flexion-") == 0.0 && drop(0, "left_elbow_flexion+") == 0.0, "a blow to the thigh does not change arm actuators");
    check(loss[0] != loss[2], "the same blow on thigh and shin changes different capabilities");
    std::printf("S3-C   bullet through muscle: spent %.0f J, %zu voxels destroyed, %s | through femur: spent %.0f J, %zu voxels destroyed, %s\n", results[4].energy_spent,
                results[4].voxels_destroyed, results[4].exited ? "exited" : "lodged", results[5].energy_spent, results[5].voxels_destroyed, results[5].exited ? "exited" : "lodged");
    check(results[5].energy_spent > results[4].energy_spent * 1.2, "the same bullet spends more energy through the femur than through the muscle beside it");
    check(drop(5, "left_knee_flexion+") > drop(4, "left_knee_flexion+") + 0.3, "a bullet through bone costs capabilities that the same bullet through muscle leaves intact");
}

// ---- S3-D / S3-E ------------------------------------------------------------------
std::string scenario_text(const std::string& schema, const std::string& events, double duration) {
    return "{\"name\":\"t\",\"schema\":\"" + sarx_test::root() + schema + "\",\"duration\":" + std::to_string(duration) + ",\"fps\":60,\"events\":[" + events + "]}";
}

void test_repeated_injuries() {
    const std::string events =
        "{\"t\":0.3,\"intent\":{\"kind\":\"walk\"}},"
        "{\"t\":1.2,\"damage\":{\"type\":\"crush\",\"articulation\":\"right_knee\",\"along\":-0.5,\"offset\":[0,0,0.05],\"radius\":0.07,\"energy\":150}},"
        "{\"t\":1.8,\"damage\":{\"type\":\"crush\",\"articulation\":\"right_knee\",\"along\":-0.5,\"offset\":[0,0,0.05],\"radius\":0.07,\"energy\":150}},"
        "{\"t\":2.2,\"damage\":{\"type\":\"sever\",\"articulation\":\"left_elbow\",\"along\":-0.4,\"radius\":0.1}},"
        "{\"t\":2.6,\"damage\":{\"type\":\"crush\",\"articulation\":\"right_knee\",\"along\":-0.5,\"offset\":[0,0,0.05],\"radius\":0.07,\"energy\":150}}";
    std::string digest[2], cap[2], tsv[2];
    for (int run = 0; run < 2; ++run) {
        Scenario sc(Json::parse(scenario_text("/assets/anatomy/quaternius_humanoid.json", events, 3.4)), ".");
        std::map<std::string, double> last = capacities(sc.controller().capability());
        bool monotone = true, within = true;
        std::size_t drops = 0;
        while (!sc.done()) {
            sc.advance();
            const auto now = capacities(sc.controller().capability());
            for (const auto& kv : now) {
                if (kv.second > last[kv.first] + 1e-12) monotone = false;
                if (kv.second < last[kv.first] - 1e-12) ++drops;
            }
            last = now;
            const ScenarioFrame& f = sc.frames().back();
            for (std::size_t d = 0; d < f.torque.size(); ++d)
                within = within && f.torque[d] <= f.limit_positive[d] + 1e-9 && f.torque[d] >= -f.limit_negative[d] - 1e-9;
        }
        if (run == 0) {
            const CapabilitySnapshot& s = sc.controller().capability();
            std::printf("S3-D repeated  4 injuries while walking: capacity drops observed=%zu, replans=%zu, final mode=%s, right knee extensor %.2f, left arm %s\n", drops,
                        sc.controller().status().replans, control_mode_name(sc.controller().status().mode), s.find_actuator("right_knee_flexion-")->capacity,
                        capability_status_name(s.find_chain("left_arm")->status));
            check(monotone, "no actuator regains capacity across repeated injuries (no spontaneous healing)");
            check(within, "commanded torque stays within the motor budget on every frame and DOF");
            check(drops >= 3, "the injuries are registered as separate capability drops");
            check(s.find_actuator("left_elbow_flexion+")->capacity == 0.0 && s.find_actuator("left_elbow_flexion-")->capacity == 0.0
                  && s.torque_limit(sc.controller().motor().find_dof("left_elbow_flexion"), +1) == 0.0,
                  "the joint proximal to a severed segment has zero motor authority");
            check(s.find_chain("left_arm")->status == CapabilityStatus::Invalid && s.find_chain("left_arm")->reach == 0.0, "the severed arm chain is Invalid");
            check(sc.runtime().islands().size() >= 2, "the severed arm segment is its own island");
            // S3-E: the time series carries the budgets.
            const std::string t = sc.tsv();
            check(t.find("right_knee_flexion.avail_neg") != std::string::npos && t.find("right_leg.motor") != std::string::npos && t.find("left_elbow_flexion.torque") != std::string::npos,
                  "per-frame time series exposes budgets, torques and chain capacities");
            const auto& fr = sc.frames();
            const int d = sc.controller().motor().find_dof("right_knee_flexion");
            check(fr[60].limit_negative[static_cast<std::size_t>(d)] > fr[80].limit_negative[static_cast<std::size_t>(d)], "the budget drop is visible at the injury frame");
        }
        digest[run] = hex64(sc.runtime().state_digest());
        cap[run] = sc.controller().capability().to_json().dump();
        Json s = sc.summary();
        tsv[run] = std::to_string(sc.controller().status().distance) + control_mode_name(sc.controller().status().mode);
    }
    std::printf("S3-D replay    state digest %s == %s\n", digest[0].c_str(), digest[1].c_str());
    check(digest[0] == digest[1], "deterministic replay: identical physical state digest");
    check(cap[0] == cap[1] && tsv[0] == tsv[1], "deterministic replay: identical capability snapshot and controller outcome");
}

void test_thresholds_symmetry_hysteresis(const World& w) {
    // Symmetry: mirrored injuries give mirrored capability.
    double c[2] = {0, 0};
    const char* sides[2] = {"left", "right"};
    for (int i = 0; i < 2; ++i) {
        AnatomicalRuntime rt(w.bound);
        const CapabilityModel model(w.bound, rt);
        const std::string spec = std::string("{\"type\":\"crush\",\"articulation\":\"") + sides[i] + "_knee\",\"along\":-0.5,\"offset\":[0,0,0.05],\"radius\":0.07,\"energy\":400}";
        rt.apply_damage(Scenario::make_damage(damage_json(spec), w.bound, {}));
        rt.step(kDt);
        c[i] = model.evaluate(rt).find_actuator(std::string(sides[i]) + "_knee_flexion-")->capacity;
    }
    std::printf("S3-E symmetry  mirrored thigh crush: left extensor %.3f, right extensor %.3f\n", c[0], c[1]);
    check(c[0] < 0.95 && std::abs(c[0] - c[1]) < 0.05, "mirrored injuries give the same capacity within 0.05");

    // Hysteresis: committing to an action needs more margin than continuing it.
    AnatomicalRuntime rt(w.bound);
    AdaptiveController ctl(w.bound, rt);
    const MotorRoot& root = ctl.motor().root();
    const Vec3 target = root.position + Vec3{-0.25, 0.30, 0.40};
    int arm = -1;
    for (int ch = 0; ch < static_cast<int>(ctl.motor().chain_count()); ++ch)
        if (ctl.motor().chain_name(ch) == "right_arm") arm = ch;
    int band = 0, violations = 0;
    double first_refused = -1.0, first_aborted = -1.0;
    for (double payload = 0.0; payload <= 40.0; payload += 0.5) {
        const bool commit = ctl.check_reach(arm, target, payload, ctl.config().commit_margin).feasible;
        const bool keep = ctl.check_reach(arm, target, payload, ctl.config().abort_margin).feasible;
        if (commit && !keep) ++violations;
        if (!commit && keep) ++band;
        if (!commit && first_refused < 0.0) first_refused = payload;
        if (!keep && first_aborted < 0.0) first_aborted = payload;
    }
    std::printf("S3-E hysteresis reach with payload: new commit refused from %.1f kg, an action under way aborts from %.1f kg (band of %d half-kg steps)\n", first_refused, first_aborted, band);
    check(violations == 0, "anything that may be committed may also be continued");
    check(band >= 2 && first_aborted > first_refused, "there is a hysteresis band between commit and abort");
}

} // namespace

int main() {
    const World q("/assets/anatomy/quaternius_humanoid.json");
    const World b("/assets/anatomy/sarx_brawler.json");
    test_unit_model(q);
    test_unit_model(b);
    test_same_command_graded(q);
    test_location_and_material(q);
    test_repeated_injuries();
    test_thresholds_symmetry_hysteresis(q);
    return sarx_test::finish("SARX-3 capability tests");
}
