// SARX-4 acceptance matrix. Every case is a scenario file in scenarios/ that
// the same runner (and the same sarx_unified binary) plays; the checks read
// the per-frame record and the controller's event log.
//
// Thresholds were fixed before the held-out severities were first run
// (docs/sarx_1_4_acceptance.md records the development set and the history):
//
//   kMinWalk        intact walk must cover at least this distance
//   kIntactSlip     planted-contact drift allowed for an intact gait
//   kInjuredSlip    planted-contact drift allowed while a damaged leg gives way
//   kTurnYaw        heading change required from 2.5 s at 0.4 rad/s (1.0 rad commanded)
//   kStopSpeed      root speed at the end of a stop
//   kReachError     end-effector error for a reach that reports success
//   kBalance        the controller's own fall threshold; a non-fallen frame
//                   may not be below it for longer than the fall timer
//   kAfterInjury    distance an adapted gait must still cover after the injury

#include "sarx/scenario.hpp"
#include "sarx_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>

using namespace sarx;
using sarx_test::check;

namespace {

constexpr double kMinWalk = 1.5, kIntactSlip = 0.03, kInjuredSlip = 0.25, kTurnYaw = 0.6, kStopSpeed = 0.05;
constexpr double kReachError = 0.03, kAfterInjury = 0.30, kTorqueEps = 1e-9;

struct Run {
    std::unique_ptr<Scenario> sc;
    std::string name;
    bool fell{false}, torque_ok{true}, monotone{true};
    double first_fall{-1.0}, min_margin{1e9}, min_height{1e9}, min_stride{1.0};
    std::string events;  // controller events, one per line

    explicit Run(const std::string& file) : name(file) {
        sc = Scenario::load(sarx_test::root() + "/scenarios/" + file + ".json");
        std::map<std::string, double> last;
        for (const auto& a : sc->controller().capability().actuators) last[a.name] = a.capacity;
        while (!sc->done()) {
            sc->advance();
            const ScenarioFrame& f = sc->frames().back();
            if (f.mode == ControlMode::Falling || f.mode == ControlMode::Down) {
                if (!fell) first_fall = f.time;
                fell = true;
            } else {
                min_margin = std::min(min_margin, f.balance_margin);
                min_height = std::min(min_height, f.height_ratio);
            }
            if (f.mode == ControlMode::Walk) min_stride = std::min(min_stride, f.stride_scale);
            for (std::size_t d = 0; d < f.torque.size(); ++d)
                torque_ok = torque_ok && f.torque[d] <= f.limit_positive[d] + kTorqueEps && f.torque[d] >= -f.limit_negative[d] - kTorqueEps;
            for (const auto& a : sc->controller().capability().actuators) {
                if (a.capacity > last[a.name] + 1e-12) monotone = false;
                last[a.name] = a.capacity;
            }
        }
        for (const auto& e : sc->controller().events()) events += e.kind + ": " + e.detail + "\n";
    }
    [[nodiscard]] const ControllerStatus& st() const { return sc->controller().status(); }
    [[nodiscard]] const ScenarioFrame& last() const { return sc->frames().back(); }
    [[nodiscard]] const ScenarioFrame& at(double t) const { return sc->frames()[std::min(sc->frames().size() - 1, static_cast<std::size_t>(std::llround(t / sc->dt())))]; }
    [[nodiscard]] bool has(const std::string& text) const { return events.find(text) != std::string::npos; }
    [[nodiscard]] double capacity(const std::string& actuator) const {
        const ActuatorState* a = sc->controller().capability().find_actuator(actuator);
        return a ? a->capacity : -1.0;
    }
    void report(const char* gate) const {
        std::printf("%s %-32s final=%-14s dist=%.2f m slip=%.3f m replans=%zu min_margin=%+.3f min_height=%.2f min_stride=%.2f fell=%s result='%s'\n     reason: %s\n", gate, name.c_str(),
                    control_mode_name(st().mode), st().distance, st().foot_slip, st().replans, min_margin > 1e8 ? 0.0 : min_margin, min_height > 1e8 ? 0.0 : min_height, min_stride,
                    fell ? "yes" : "no", st().action_result.substr(0, 60).c_str(), st().reason.substr(0, 150).c_str());
    }
    // Common honesty checks: budgets, no healing, and no "standing" frame that
    // violates the controller's own fall criteria.
    void invariants() const {
        check(torque_ok, name + ": motor torque within the directional budget on every frame and DOF");
        check(monotone, name + ": no actuator regains capacity");
        if (!fell) check(min_height >= sc->controller().config().collapse_height, name + ": never below the collapse height while reported upright");
    }
};

void walk_turn_stop(const char* gate, const std::string& file) {
    const Run r(file);
    r.report(gate);
    r.invariants();
    check(!r.fell, file + ": no fall");
    check(r.st().distance >= kMinWalk, file + ": walks at least 1.5 m");
    check(r.st().foot_slip <= kIntactSlip, file + ": planted feet stay within 3 cm");
    const double yaw = std::abs(r.at(5.2).yaw - r.at(2.5).yaw);
    std::printf("     heading change during the turn: %.2f rad (commanded 1.00)\n", yaw);
    check(yaw >= kTurnYaw, file + ": turns by at least 0.6 rad");
    check(r.st().mode == ControlMode::Stand && r.last().speed <= kStopSpeed, file + ": stops and stands");
    check(r.st().replans == 0, file + ": an intact body does not replan");
    check(r.min_margin >= r.sc->controller().config().balance_margin, file + ": balance margin never below the fall threshold");
}

void partial_impairment(const char* gate, const std::string& file, const std::string& extensor, double injury_time, std::vector<double>& capacities) {
    const Run a(file), b(file + "_ablation");
    a.report(gate);
    b.report(gate);
    a.invariants();
    check(b.torque_ok, file + "_ablation: torque within budget (the ablation is limited by the same motors)");
    const double cap = a.capacity(extensor);
    capacities.push_back(cap);
    std::printf("     %s capacity after injury %.3f; distance after injury: adaptive %.2f m, ablation %.2f m\n", extensor.c_str(), cap, a.st().distance - a.at(injury_time).distance,
                b.st().distance - b.at(injury_time).distance);
    check(cap > 0.05 && cap < 0.90, file + ": the injury is partial (degraded, not invalid)");
    check(std::abs(cap - b.capacity(extensor)) < 1e-12, file + ": adaptive and ablation runs receive the identical injury");
    check(!a.fell, file + ": the adaptive controller does not fall");
    check(a.st().replans >= 1 && a.has("replan"), file + ": the injury triggers a replan");
    check(a.min_stride < 0.999 || a.has("knee reserve 0.5") || a.has("knee reserve 0.0"), file + ": the gait plan changes (shorter stride or stiffer knee)");
    check(a.st().distance - a.at(injury_time).distance >= kAfterInjury, file + ": keeps walking after the injury");
    check(a.st().foot_slip <= kInjuredSlip, file + ": planted-contact drift within the injured-gait bound");
    check(a.st().distance >= b.st().distance - 1e-9, file + ": adaptive covers at least the ablation's distance");
    check(b.fell || a.st().max_saturation_time <= b.st().max_saturation_time, file + ": the ablation falls or saturates longer (the adaptation matters)");
}

void support_loss(const char* gate, const std::string& file, const std::string& leg_chain) {
    const Run r(file);
    r.report(gate);
    r.invariants();
    const double t_injury = 2.6;
    const ScenarioFrame& before = r.at(t_injury - 0.02);
    check(before.mode == ControlMode::Walk, file + ": walking when the injury happens");
    check(r.fell && r.first_fall >= t_injury - 1e-6 && r.first_fall <= t_injury + 0.5, file + ": falls within 0.5 s of losing the supporting leg");
    check(r.st().mode == ControlMode::Down || r.st().mode == ControlMode::Falling, file + ": ends fallen (no recovery is claimed)");
    check(r.sc->runtime().body().rig_released(), file + ": the fall hands the body to the dynamic solver");
    check(r.sc->runtime().islands().size() >= 2, file + ": the severed limb is a separate island");
    const ChainCapability* leg = r.sc->controller().capability().find_chain(leg_chain);
    check(leg && leg->status == CapabilityStatus::Invalid, file + ": the leg chain is Invalid");
    // Height of the physical body (largest island), not of the kinematic
    // root, which is abandoned when the rig is released.
    auto body_height = [&](const Scenario& sc) {
        const AnatomyIsland* big = nullptr;
        for (const auto& i : sc.runtime().islands())
            if (!big || i.voxels > big->voxels) big = &i;
        return big ? big->center_of_mass.y : 0.0;
    };
    const double h_end = body_height(*r.sc), h_stand = before.com.y;
    check(h_end < 0.6 * h_stand, file + ": the body's centre of mass ends well below standing height");
    check(r.has("fall:"), file + ": a fall event with a reason is logged");
    std::printf("     fall began %.3f s after the injury; body COM height %.2f m at the end (%.2f m walking); islands %zu\n", r.first_fall - t_injury, h_end, h_stand,
                r.sc->runtime().islands().size());
}

void reach_alternative(const char* gate, const std::string& file, const std::string& lost, const std::string& other, bool possible) {
    const Run r(file);
    r.report(gate);
    r.invariants();
    check(!r.fell, file + ": no fall");
    check(r.has("commit " + lost), file + ": the reach is committed with " + lost);
    check(r.has("abandon " + lost), file + ": the reach is abandoned when the arm is lost");
    if (possible) {
        check(r.st().action_result == "reached:" + other, file + ": the other arm completes the reach");
        // Error when the reach completed (the arm returns to neutral afterwards).
        check(r.has("reached with " + other) && r.st().reach_error <= kReachError, file + ": the other hand reached within 3 cm of the target");
    } else {
        check(r.st().action_result.rfind("failed", 0) == 0, file + ": the action reports failure");
        check(r.st().action_result.find(other) != std::string::npos && r.st().action_result.find("out of reach") != std::string::npos, file + ": the failure names the other arm and why");
        check(r.st().mode == ControlMode::Stand, file + ": returns to standing");
    }
}

void group_a() { walk_turn_stop("S4-A", "s4a_q_walk_turn_stop"); }

void group_b() {
    std::vector<double> caps;
    partial_impairment("S4-B", "s4b_q_knee_e500", "left_knee_flexion-", 3.5, caps);
    partial_impairment("S4-B", "s4b_q_knee_e700", "left_knee_flexion-", 3.5, caps);
    check(caps[1] < caps[0] - 0.05, "S4-B: the two held-out severities are different grades");
}

// SARX-4R5: predictive rollouts are faithful copies and the committed plan
// matches what its rollout predicted.
void group_p() {
    {
        auto a = Scenario::load(sarx_test::root() + "/scenarios/s4b_q_knee_e500.json");
        while (a->frames().size() < 230) a->advance();
        auto b = a->rollout_copy();
        for (int i = 0; i < 60; ++i) { a->advance(); b->advance(); }
        check(a->runtime().state_digest() == b->runtime().state_digest(), "S4-P: a rollout copy continues bit-identically (state digest)");
        check(a->controller().status().distance == b->controller().status().distance && a->controller().status().mode == b->controller().status().mode,
              "S4-P: a rollout copy continues bit-identically (controller)");
    }
    for (const std::string file : {"s4b_q_knee_e500", "s4b_q_knee_e700", "s4g_b_knee_e350"}) {
        const Run r(file), ab(file + "_ablation");
        const auto& preds = r.sc->predictions();
        check(!preds.empty(), file + ": the damage replan is followed by a predictive decision");
        check(ab.sc->predictions().empty(), file + "_ablation: the ablation never predicts");
        for (const auto& p : preds) {
            double chosen = -1e300;
            for (const auto& [label, score] : p.scores)
                if (label == p.chosen) chosen = score;
            std::printf("     %s prediction at %.2f s: chose '%s' (%zu candidates, %.0f ms)\n", file.c_str(), p.time, p.chosen.c_str(), p.scores.size(), p.wall_ms);
            if (chosen > -250.0) {
                bool fell_in_horizon = false;
                for (const ScenarioFrame& f : r.sc->frames())
                    if (f.time > p.time && f.time <= p.time + r.sc->controller().config().predict_horizon - 1e-9)
                        fell_in_horizon = fell_in_horizon || f.mode == ControlMode::Falling || f.mode == ControlMode::Down;
                check(!fell_in_horizon, file + ": the committed plan does not fall within its predicted horizon");
            }
        }
    }
}

void group_c() { support_loss("S4-C", "s4c_q_sever_stance", "left_leg"); }

void group_d() {
    {
        const Run r("s4d_q_reach_partial_e200");
        r.report("S4-D");
        r.invariants();
        const double cap = r.sc->controller().capability().find_chain("right_arm")->motor_capacity;
        std::printf("     right arm motor capacity %.2f\n", cap);
        check(cap > 0.05 && cap < 0.90, "s4d e200: the arm is partially impaired");
        check(r.st().action_result == "reached:right_arm" && !r.has("abandon"), "s4d e200: the committed arm still completes the loaded reach");
        check(r.st().reach_error <= kReachError, "s4d e200: within 3 cm of the target");
    }
    {
        const Run r("s4d_q_reach_partial_e320");
        r.report("S4-D");
        r.invariants();
        const ChainCapability* arm = r.sc->controller().capability().find_chain("right_arm");
        std::printf("     right arm motor capacity %.2f, effector attached %.0f%%\n", arm->motor_capacity, 100 * arm->effector_fraction);
        check(arm->effector_fraction == 1.0 && arm->motor_capacity > 0.05, "s4d e320: the arm is present and partially impaired, not lost");
        check(r.has("abandon right_arm") && r.has("torque budget"), "s4d e320: the reach is abandoned because of the torque budget");
        check(r.st().action_result == "reached:left_arm", "s4d e320: the intact arm takes over and reaches");
        check(!r.fell, "s4d e320: no fall");
    }
}

void group_e() {
    reach_alternative("S4-E", "s4e_q_reach_sever_alt", "right_arm", "left_arm", true);
    reach_alternative("S4-E", "s4e_q_reach_sever_noalt", "right_arm", "left_arm", false);
}

void group_f() {
    for (const char* file : {"s4f_q_multi_a", "s4f_q_multi_b"}) {
        const Run a(file), b(file);
        a.report("S4-F");
        a.invariants();
        std::printf("     replay: state %s / %s, %zu frames\n", hex64(a.sc->runtime().state_digest()).c_str(), hex64(b.sc->runtime().state_digest()).c_str(), a.sc->frames().size());
        check(a.sc->runtime().state_digest() == b.sc->runtime().state_digest(), std::string(file) + ": identical state digest on replay");
        check(a.sc->tsv(false) == b.sc->tsv(false), std::string(file) + ": identical per-frame record on replay");
        check(a.events == b.events, std::string(file) + ": identical controller decisions on replay");
        check(a.st().replans >= 3, std::string(file) + ": each injury is replanned");
        check(a.sc->damage_results().size() == 4, std::string(file) + ": four injuries applied");
        if (!a.fell) check(a.st().foot_slip <= kInjuredSlip, std::string(file) + ": planted-contact drift within the injured-gait bound");
    }
    const Run a("s4f_q_multi_a"), b("s4f_q_multi_b");
    check(a.sc->tsv(false) != b.sc->tsv(false), "S4-F: the two injury schedules give different motion");
}

void group_g() {
    walk_turn_stop("S4-G", "s4g_b_walk_turn_stop");
    std::vector<double> caps;
    partial_impairment("S4-G", "s4g_b_knee_e250", "knee_L_bend-", 3.5, caps);
    partial_impairment("S4-G", "s4g_b_knee_e350", "knee_L_bend-", 3.5, caps);
    check(caps[1] < caps[0] - 0.05, "S4-G: the two held-out severities are different grades");
    support_loss("S4-G", "s4g_b_sever_stance", "leg_L");
    reach_alternative("S4-G", "s4g_b_reach_sever_alt", "arm_R", "arm_L", true);
    reach_alternative("S4-G", "s4g_b_reach_sever_noalt", "arm_R", "arm_L", false);
}

void group_h() {
    {
        const Run r("s4h_q_unreachable");
        r.report("S4-H");
        r.invariants();
        check(r.st().action_result.rfind("failed", 0) == 0 && r.st().action_result.find("out of reach") != std::string::npos, "s4h unreachable: reports failure with the reason");
        check(!r.has("commit "), "s4h unreachable: no arm is committed to an unreachable target");
        check(r.st().mode == ControlMode::Stand && !r.fell, "s4h unreachable: keeps standing");
    }
    {
        const Run r("s4h_q_too_heavy");
        r.report("S4-H");
        r.invariants();
        check(r.st().action_result.rfind("failed", 0) == 0 && r.st().action_result.find("torque budget") != std::string::npos, "s4h too heavy: reports failure with the torque reason");
        check(!r.has("commit "), "s4h too heavy: no arm is committed");
    }
    {
        const Run r("s4h_q_walk_one_leg");
        r.report("S4-H");
        r.invariants();
        bool walked = false;
        for (const auto& f : r.sc->frames()) walked = walked || f.mode == ControlMode::Walk;
        check(!walked, "s4h one leg: walking is never started");
        check(r.st().distance < 0.30, "s4h one leg: the body does not travel");
        check(r.st().mode == ControlMode::SingleSupport || r.fell, "s4h one leg: balances on the remaining leg or falls - no walking pose is faked");
        check(r.st().reason.find("left_leg") != std::string::npos, "s4h one leg: the reason names the lost leg");
    }
    {
        const Run r("s4h_q_both_knees");
        r.report("S4-H");
        r.invariants();
        check(r.fell && r.st().mode == ControlMode::Down, "s4h both knees: honest fall");
        check(r.has("fall:") && r.st().reason.find("no supporting limb") != std::string::npos, "s4h both knees: the reason says no supporting limb remains");
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::string which = argc > 1 ? argv[1] : "all";
    struct G { const char* id; void (*fn)(); };
    const G groups[] = {{"A", group_a}, {"B", group_b}, {"C", group_c}, {"D", group_d}, {"E", group_e}, {"F", group_f}, {"G", group_g}, {"H", group_h}, {"P", group_p}};
    bool ran = false;
    for (const G& g : groups)
        if (which == "all" || which == g.id) { g.fn(); ran = true; }
    if (!ran) { std::fprintf(stderr, "unknown group '%s' (A..H or all)\n", which.c_str()); return 2; }
    return sarx_test::finish(("SARX-4 acceptance group " + which).c_str());
}
