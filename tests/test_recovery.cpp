// SARX-4R6: autonomous fall recovery.
//
// Predeclared gates (fixed before the scenarios were evaluated by this test):
//   R6-A  after a settled fall the controller either recovers to Stand or
//         stays Down with a stated reason -- per scenario the expected
//         outcome is fixed below;
//   R6-B  no pose snap: during recovery (including the re-acquisition
//         frame) no live voxel moves more than 0.10 m in one 1/60 s frame;
//   R6-C  no ground penetration by re-driven voxels during recovery: the
//         lowest rig-driven voxel bottom stays above ground - 0.02 m;
//   R6-D  after recovering it keeps standing to the end (>= 2 s) at a root
//         height ratio >= 0.95;
//   R6-E  detached branches never regain rig authority; voxels simulated at
//         release (wounds) stay simulated.
#include "sarx/scenario.hpp"
#include "sarx_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using namespace sarx;
using sarx_test::check;

namespace {

void run(const std::string& file, bool expect_recover, const std::string& expect_reason = "") {
    auto sc = Scenario::load(sarx_test::root() + "/scenarios/" + file + ".json");
    AnatomyBody& body = sc->runtime().body_mut();
    const double ground = sc->runtime().config().step.ground_height;
    const double half = 0.5 * body.voxel_size();
    std::vector<Vec3> prev(body.voxel_count());
    for (std::uint32_t v = 0; v < body.voxel_count(); ++v) prev[v] = body.voxel_center(v);
    double max_jump = 0.0, min_bottom = 1e9, recovered_at = -1.0, min_ratio_after = 1e9, min_bottom_t = 0.0, rest_bottom = 1e9;
    bool fell_after = false, detached_driven = false, wound_driven = false, saw_recovering = false;
    std::vector<std::uint8_t> dyn_at_release;
    std::vector<std::uint32_t> main_at_release;
    bool released_seen = false;
    std::vector<std::uint8_t> dyn_prev(body.voxel_count(), 0);
    std::size_t wounds = 0;
    while (!sc->done()) {
        const bool was_released = body.rig_released();
        if (!was_released)
            for (std::uint32_t v = 0; v < body.voxel_count(); ++v) dyn_prev[v] = body.voxel_alive(v) && body.voxel_dynamic(v) ? 1 : 0;
        sc->advance();
        const ScenarioFrame& f = sc->frames().back();
        if (!was_released && body.rig_released()) {
            released_seen = true;
            dyn_at_release = dyn_prev;
        }
        const bool recovering = f.mode == ControlMode::Recovering;
        if (recovering && !saw_recovering && !dyn_at_release.empty()) {
            // First re-driven frame: voxels simulated before the fall (wounds) on the main body stay simulated.
            for (std::uint32_t v = 0; v < body.voxel_count(); ++v) {
                if (!dyn_at_release[v] || !body.voxel_alive(v) || sc->runtime().island_of_voxel(v) != sc->runtime().rig_island()) continue;
                ++wounds;
                if (!body.voxel_dynamic(v)) wound_driven = true;
            }
        }
        saw_recovering = saw_recovering || recovering;
        for (std::uint32_t v = 0; v < body.voxel_count(); ++v) {
            if (!body.voxel_alive(v)) continue;
            const Vec3 c = body.voxel_center(v);
            if (recovering) max_jump = std::max(max_jump, length(c - prev[v]));
            if (recovering && body.voxel_rig_enabled(v) && c.y - half < min_bottom) { min_bottom = c.y - half; min_bottom_t = f.time; }
            if (f.mode == ControlMode::Down) rest_bottom = std::min(rest_bottom, c.y - half);
            prev[v] = c;
        }
        if (recovering || (recovered_at >= 0.0)) {
            // Detached branches (any island but the rig island) must not be driven.
            for (std::uint32_t v = 0; v < body.voxel_count(); ++v)
                if (body.voxel_alive(v) && body.voxel_rig_enabled(v) && sc->runtime().island_of_voxel(v) != sc->runtime().rig_island()) detached_driven = true;
        }
        if (f.mode == ControlMode::Stand && saw_recovering && recovered_at < 0.0) recovered_at = f.time;
        if (recovered_at >= 0.0) {
            fell_after = fell_after || f.mode == ControlMode::Falling || f.mode == ControlMode::Down;
            min_ratio_after = std::min(min_ratio_after, f.height_ratio);
        }
    }
    (void)main_at_release;
    const auto& ctl = sc->controller();
    std::printf("R6 %-26s outcome='%s' recovered_at=%.2f max_jump=%.3f m min_bottom=%.3f m min_ratio_after=%.3f islands=%zu\n", file.c_str(),
                ctl.recovery_outcome().c_str(), recovered_at, max_jump, min_bottom < 1e8 ? min_bottom : 0.0, min_ratio_after < 1e8 ? min_ratio_after : 0.0,
                sc->runtime().islands().size());
    std::printf("     lowest re-driven voxel at t=%.2f; lowest voxel while lying passive %.3f m\n", min_bottom_t, rest_bottom < 1e8 ? rest_bottom : 0.0);
    for (const auto& e : ctl.events())
        if (e.kind == "recovery") std::printf("     %.2f %s\n", e.time, e.detail.c_str());
    check(released_seen, file + ": the fall released the rig");
    check(ctl.recovery_decided(), file + ": R6-A a recovery decision was made after settling");
    if (expect_recover) {
        check(recovered_at > 0.0, file + ": R6-A recovers to Stand");
        check(max_jump <= 0.10, file + ": R6-B no voxel moves more than 0.10 m in a frame during recovery");
        check(min_bottom >= ground - 0.02, file + ": R6-C re-driven voxels stay above ground - 2 cm");
        check(!fell_after && sc->frames().back().time - recovered_at >= 2.0 && min_ratio_after >= 0.95, file + ": R6-D keeps standing >= 2 s at >= 95% height");
        check(!detached_driven, file + ": R6-E no detached island is rig-driven");
        check(!wound_driven, file + ": R6-E voxels simulated at release stay simulated (" + std::to_string(wounds) + " on the main body)");
    } else {
        check(recovered_at < 0.0 && !saw_recovering, file + ": R6-A stays down");
        check(ctl.recovery_outcome().find(expect_reason) != std::string::npos, file + ": R6-A the reason names '" + expect_reason + "'");
        check(!body.voxel_count() || body.rig_released(), file + ": R6-A the body stays passive");
    }
}

// SARX-4R7: true sleep fast path and wake.
void sleep_and_wake() {
    const std::string doc = R"({"name":"sleep_wake","schema":"../assets/anatomy/quaternius_humanoid.json","duration":60,"fps":60,"seed":0,
        "controller":{"predictive":false,"recover":false},"events":[{"t":0.2,"knockdown":{"velocity":[0,0,2.5]}}]})";
    Scenario sc(Json::parse(doc), sarx_test::root() + "/scenarios");
    while (sc.frames().size() < 30) sc.advance();  // past the knock-down
    check(sc.runtime().body().rig_released() && sc.runtime().body().dynamic_voxel_count() > 0, "R7 sleep: the knocked-down body is simulated");
    int guard = 0;
    while (sc.runtime().body().dynamic_voxel_count() > 0 && guard++ < 60 * 30) sc.advance();
    sc.advance();
    check(sc.runtime().body().last_step_slept(), "R7 sleep: a settled body takes the sleep fast path");
    const auto digest = sc.runtime().state_digest();
    for (int i = 0; i < 30; ++i) sc.advance();
    check(sc.runtime().body().last_step_slept() && sc.runtime().state_digest() == digest, "R7 sleep: 30 sleeping frames leave the state unchanged");
    // Wake by damage.
    std::vector<JointTransform> lying = sc.controller().motor().joint_transforms();
    for (std::size_t j = 0; j < lying.size(); ++j) {
        JointTransform t;
        if (sc.runtime().measured_joint_transform(static_cast<std::uint16_t>(j), t)) lying[j] = t;
    }
    AnatomyDamage d = Scenario::make_damage(Json::parse(R"({"type":"crush","articulation":"left_knee","along":-0.5,"radius":0.07,"energy":300})"), sc.bound(), lying);
    (void)sc.runtime().apply_damage(d);
    sc.runtime().step(sc.dt());
    check(!sc.runtime().body().last_step_slept() && sc.runtime().body().dynamic_voxel_count() > 0, "R7 sleep: damage wakes the body");
    // Sleep again, then wake by an impulse.
    guard = 0;
    while (sc.runtime().body().dynamic_voxel_count() > 0 && guard++ < 60 * 30) sc.runtime().step(sc.dt());
    sc.runtime().step(sc.dt());
    check(sc.runtime().body().last_step_slept(), "R7 sleep: sleeps again after the damage settles");
    AnatomyBody& body = sc.runtime().body_mut();
    std::uint32_t any = 0;
    while (any < body.voxel_count() && !body.voxel_alive(any)) ++any;
    body.apply_voxel_impulse(any, Vec3{0, 0.5, 0});
    sc.runtime().step(sc.dt());
    check(!body.last_step_slept() && body.dynamic_voxel_count() > 0, "R7 sleep: an impulse wakes the body");
}

} // namespace

int main() {
    sleep_and_wake();
    run("r6_q_getup_prone", true);
    run("r6_q_getup_supine", true);
    run("r6_b_getup_prone", true);
    run("r6_b_getup_supine", true);
    run("r6_q_getup_injured", true);
    run("r6_q_getup_lost_forearm", true);
    run("r6_q_staydown_severed", false, "left_leg cannot bear weight");
    return sarx_test::finish("SARX-4R6 recovery");
}
