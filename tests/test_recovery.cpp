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

} // namespace

int main() {
    run("r6_q_getup_prone", true);
    run("r6_q_getup_supine", true);
    run("r6_b_getup_prone", true);
    run("r6_b_getup_supine", true);
    run("r6_q_getup_injured", true);
    run("r6_q_getup_lost_forearm", true);
    run("r6_q_staydown_severed", false, "left_leg cannot bear weight");
    return sarx_test::finish("SARX-4R6 recovery");
}
