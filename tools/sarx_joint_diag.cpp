// sarx_joint_diag: minimal deterministic reproductions for the SARX-4R1
// skeletal-articulation diagnosis. Builds a chain of bone segments (optionally
// wrapped in soft tissue), poses it through the rig, releases it to the
// dynamic solver and records per-substep mechanics.
//
//   sarx_joint_diag [--segments N] [--sheath N] [--angle deg] [--spin rad/s]
//                   [--gravity 0|1] [--joints 0|1] [--stack k] [--frames N]
//                   [--h metres] [--legacy 0|1] [--out trace.tsv]
//
// Exit code 0 always; the summary line carries the measurements.

#include "sarx/anatomy.hpp"
#include "sarx/scenario.hpp"

#include <map>
#include <fenv.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace sarx;

namespace {

struct Options {
    int segments{2};
    int sheath{0};
    int length{8};       // bone voxels per segment along y
    int width{2};        // bone cross-section (voxels)
    double angle{0.0};   // degrees at every joint (about z)
    double spin{0.0};    // rad/s animated rotation of the distal joints before release
    bool gravity{false};
    bool joints{true};
    double stack{3.0};
    int frames{240};
    double h{0.025};
    double height{1.0};  // release height of the lowest cell (m)
    bool legacy{false};
    bool articulated{true};
    std::string out;
    std::string scenario;
};

AnatomyDesc build_chain(const Options& o) {
    AnatomyDesc d;
    d.voxel_size = o.h;
    d.origin = {0.0, o.height, 0.0};
    for (int s = 0; s < o.segments; ++s) d.joint_names.push_back("seg" + std::to_string(s));
    d.root_joints = {0};
    if (o.articulated) {
        const double wd = (o.width + 2 * o.sheath) * o.h;
        for (int s = 0; s < o.segments; ++s) {
            d.joint_parents.push_back(s - 1);
            d.joint_rest_positions.push_back({0.5 * wd, o.height + s * o.length * o.h, 0.5 * wd});
            if (s > 0) d.joint_limits.push_back({static_cast<std::uint16_t>(s), {0, 0, 1}, -2.4, 2.4});
        }
    }
    const int w = o.width + 2 * o.sheath;
    for (int y = 0; y < o.segments * o.length; ++y)
        for (int z = 0; z < w; ++z)
            for (int x = 0; x < w; ++x) {
                AnatomyVoxelDesc v;
                v.cell = {x, y, z};
                const bool core = x >= o.sheath && x < o.sheath + o.width && z >= o.sheath && z < o.sheath + o.width;
                const int edge = std::min({x, z, w - 1 - x, w - 1 - z});
                v.tissue = core ? Tissue::Bone : (edge == 0 ? Tissue::Skin : Tissue::Muscle);
                v.joints[0] = static_cast<std::uint16_t>(y / o.length);
                v.weights[0] = 1.0f;
                d.voxels.push_back(v);
            }
    return d;
}

std::vector<JointTransform> chain_pose(const Options& o, double angle_rad) {
    std::vector<JointTransform> pose(static_cast<std::size_t>(o.segments));
    const double w = (o.width + 2 * o.sheath) * o.h;
    JointTransform acc;
    for (int s = 1; s < o.segments; ++s) {
        const Vec3 pivot{0.5 * w, o.height + s * o.length * o.h, 0.5 * w};
        acc = compose(acc, rotation_about(pivot, {0, 0, 1}, angle_rad));
        pose[static_cast<std::size_t>(s)] = acc;
    }
    return pose;
}

} // namespace

int main(int argc, char** argv) {
    Options o;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string k = argv[i];
        const char* v = argv[i + 1];
        if (k == "--segments") o.segments = std::atoi(v);
        else if (k == "--sheath") o.sheath = std::atoi(v);
        else if (k == "--length") o.length = std::atoi(v);
        else if (k == "--width") o.width = std::atoi(v);
        else if (k == "--angle") o.angle = std::atof(v);
        else if (k == "--spin") o.spin = std::atof(v);
        else if (k == "--gravity") o.gravity = std::atoi(v) != 0;
        else if (k == "--joints") o.joints = std::atoi(v) != 0;
        else if (k == "--stack") o.stack = std::atof(v);
        else if (k == "--frames") o.frames = std::atoi(v);
        else if (k == "--h") o.h = std::atof(v);
        else if (k == "--height") o.height = std::atof(v);
        else if (k == "--legacy") o.legacy = std::atoi(v) != 0;
        else if (k == "--articulated") o.articulated = std::atoi(v) != 0;
        else if (k == "--out") o.out = v;
        else if (k == "--scenario") o.scenario = v;
        else { std::fprintf(stderr, "unknown option %s\n", k.c_str()); return 2; }
    }
    const double kPi = 3.14159265358979323846;
#if defined(__linux__)
    if (std::getenv("SARX_TRAP_FPE")) feenableexcept(FE_INVALID | FE_DIVBYZERO);
#endif
    if (!o.scenario.empty()) {
        // Full-body mode: the registered scenario runs through the canonical
        // runtime; mechanics are recorded from the moment the rig releases.
        auto sc = Scenario::load(o.scenario);
        sc->runtime().config().step.bone_joints = o.joints;
        sc->runtime().config().step.legacy_bone_joints = o.legacy;
        if (std::getenv("SARX_DIAG_NO_COMPONENT_CONTACTS")) sc->runtime().config().step.enable_component_contacts = false;
        std::FILE* out = o.out.empty() ? nullptr : std::fopen(o.out.c_str(), "w");
        if (out) std::fprintf(out, "frame\tsubstep\tdynamic\tkinetic\tpotential\ttotal\tpy\tcom_y\tbond_gap_proxy\tjoint_gap\tmax_speed\tlowest\n");
        std::size_t frame = 0;
        bool finite = true, released = false;
        double e_release = 0.0, e_max = -1e300, ke_max = 0.0, gap_max = 0.0, speed_max = 0.0, lowest = 1e30;
        AnatomyBody& body = sc->runtime().body_mut();
        if (std::getenv("SARX_JOINT_TRACE")) body.set_joint_trace(stderr);
        body.set_substep_observer([&](int sub) {
            if (!body.rig_released()) return;
            const AnatomyMechanics m = body.mechanics();
            const double e = m.kinetic + m.potential;
            if (!released) { released = true; e_release = e; }
            finite = finite && m.finite;
            e_max = std::max(e_max, e);
            ke_max = std::max(ke_max, m.kinetic);
            gap_max = std::max(gap_max, m.max_joint_gap);
            speed_max = std::max(speed_max, m.max_speed);
            if (std::getenv("SARX_FAST_VOXELS") && (m.max_speed > 15.0 || (std::getenv("SARX_FAST_AFTER") && frame >= std::strtoul(std::getenv("SARX_FAST_AFTER"), nullptr, 10) && sub == 0))) {
                const double thr = std::atof(std::getenv("SARX_FAST_VOXELS"));
                std::map<std::string, int> hist;
                for (std::uint32_t v = 0; v < body.voxel_count(); ++v) {
                    if (!body.voxel_alive(v)) continue;
                    const double sp = length(body.voxel_velocity(v));
                    if (sp > thr) ++hist[body.joint_names()[body.voxel_primary_joint(v)] + "/t" + std::to_string(int(body.voxel_tissue(v))) + "/c" + std::to_string(body.component_of(v))];
                }
                {
                    std::uint32_t best = 0; double bs = -1;
                    for (std::uint32_t v = 0; v < body.voxel_count(); ++v) {
                        if (!body.voxel_alive(v)) continue;
                        const double sp = length(body.voxel_velocity(v));
                        if (sp > bs) { bs = sp; best = v; }
                    }
                    const Vec3 c = body.voxel_center(best), vv = body.voxel_velocity(best);
                    std::printf("top v%u %s t%d c=(%.4f %.4f %.4f) v=(%.3f %.3f %.3f) ", best, body.joint_names()[body.voxel_primary_joint(best)].c_str(), int(body.voxel_tissue(best)), c.x, c.y, c.z, vv.x, vv.y, vv.z);
                }
                std::printf("fast f%zu s%d:", frame, sub);
                for (auto& [k, c] : hist) std::printf(" %s=%d", k.c_str(), c);
                std::printf("\n");
            }
            lowest = std::min(lowest, m.lowest);
            if (out) std::fprintf(out, "%zu\t%d\t%zu\t%.6g\t%.6g\t%.6g\t%.6g\t%.5f\t%.6g\t%.6g\t%.6g\t%.5f\n", frame, sub, m.dynamic_voxels, m.kinetic, m.potential, e, m.linear_momentum.y, m.com.y, m.bond_gap_proxy, m.max_joint_gap, m.max_speed, m.lowest);
        });
        const std::size_t bonds0 = body.stats().live_bonds;
        std::size_t release_frame = 0, bonds_at_release = 0;
        while (!sc->done()) {
            const bool was = body.rig_released();
            if (std::getenv("SARX_BOND_STATS") && ((frame >= 154 && frame <= 156) || frame >= 326)) { std::printf("pre f%zu ", frame); body.debug_bond_stats(stdout); }
            sc->advance();
            if (std::getenv("SARX_BOND_STATS") && (!was && body.rig_released())) { std::printf("f%zu rel=%d ", frame, body.rig_released() ? 1 : 0); body.debug_bond_stats(stdout); }
            if (!was && body.rig_released()) { release_frame = frame; bonds_at_release = body.stats().live_bonds; }
            ++frame;
        }
        if (std::getenv("SARX_BOND_STATS")) { std::printf("end "); body.debug_bond_stats(stdout); }
        if (const char* q = std::getenv("SARX_VOXEL_BONDS")) {
            const std::uint32_t qv = static_cast<std::uint32_t>(std::atoi(q));
            std::size_t live = 0, all = 0;
            for (std::size_t b = 0; b < body.bond_count(); ++b) {
                if (body.bond_voxel_a(b) != qv && body.bond_voxel_b(b) != qv) continue;
                ++all; if (body.bond_active(b)) ++live;
                const std::uint32_t o = body.bond_voxel_a(b) == qv ? body.bond_voxel_b(b) : body.bond_voxel_a(b);
                std::printf("bond to v%u %s t%d live=%d\n", o, body.joint_names()[body.voxel_primary_joint(o)].c_str(), int(body.voxel_tissue(o)), body.bond_active(b) ? 1 : 0);
            }
            std::printf("v%u bonds %zu live %zu\n", qv, all, live);
        }
        if (out) std::fclose(out);
        // Spread: farthest live voxel from the largest island's centre.
        const auto& comps = body.components();
        std::size_t big = 0;
        for (std::size_t c = 0; c < comps.size(); ++c) if (comps[c].voxels.size() > comps[big].voxels.size()) big = c;
        Vec3 centre{};
        for (auto v : comps[big].voxels) centre += body.voxel_center(v);
        centre = centre / static_cast<double>(comps[big].voxels.size());
        double spread = 0.0, extent = 0.0;
        for (std::uint32_t v = 0; v < body.voxel_count(); ++v) if (body.voxel_alive(v)) spread = std::max(spread, length(body.voxel_center(v) - centre));
        std::uint32_t far = comps[big].voxels.front();
        for (auto v : comps[big].voxels) if (length(body.voxel_center(v) - centre) > extent) { extent = length(body.voxel_center(v) - centre); far = v; }
        {
            const auto js = body.voxel_joints(far);
            const auto ws = body.voxel_weights(far);
            const Vec3 c = body.voxel_center(far), t = body.voxel_target(far);
            std::printf("  farthest voxel %u %s at (%.2f %.2f %.2f) target (%.2f %.2f %.2f) joints", far, tissue_name(body.voxel_tissue(far)), c.x, c.y, c.z, t.x, t.y, t.z);
            for (int k = 0; k < 4; ++k) if (js[k] != kNoJoint && ws[k] > 0) std::printf(" %s:%.2f", body.joint_names()[js[k]].c_str(), ws[k]);
            std::size_t far_count = 0;
            for (auto v : comps[big].voxels) if (length(body.voxel_center(v) - centre) > 1.3) ++far_count;
            std::printf("  voxels beyond 1.3 m: %zu\n", far_count);
        }
        std::printf("scenario=%s joints=%d legacy=%d release_frame=%zu\n", sc->name().c_str(), o.joints ? 1 : 0, o.legacy ? 1 : 0, release_frame);
        std::printf("  E at release=%.4g J  E max=%.4g J (ratio %.4f)  KE max=%.4g J  max joint gap=%.4g m  max speed=%.4g m/s  lowest=%.4f m  finite=%d\n", e_release, e_max, e_max / e_release, ke_max, gap_max, speed_max, lowest, finite ? 1 : 0);
        std::printf("  islands=%zu  bonds live start/release/end=%zu/%zu/%zu  farthest voxel from main island centre=%.3f m  main island radius=%.3f m  fragments=%zu joints=%zu\n", comps.size(), bonds0, bonds_at_release, body.stats().live_bonds, spread, extent, body.bone_fragment_count(), body.bone_joint_count());
        return 0;
    }
    AnatomyBody body(build_chain(o));
    AnatomyStepConfig cfg;
    cfg.bone_joints = o.joints;
    cfg.legacy_bone_joints = o.legacy;
    cfg.stack_mass_scaling = o.stack;
    cfg.threads = 1;
    cfg.sleep_frames = 0;
    if (!o.gravity) cfg.gravity = {};
    const double dt = 1.0 / 60.0;
    const double a0 = o.angle * kPi / 180.0;

    body.set_pose(chain_pose(o, a0));
    body.snap_to_pose();
    // Animated lead-in so that a moving release carries rig velocity.
    const int lead = 12;
    for (int f = 1; f <= lead; ++f) {
        body.set_pose(chain_pose(o, a0 + o.spin * dt * f));
        body.step(dt, cfg);
    }
    body.release_rig();

    std::FILE* out = o.out.empty() ? nullptr : std::fopen(o.out.c_str(), "w");
    if (out) std::fprintf(out, "frame\tsubstep\tkinetic\tpotential\ttotal\tpx\tpy\tpz\tlx\tly\tlz\tcom_x\tcom_y\tcom_z\tbond_gap_proxy\tjoint_gap\tmax_speed\tlowest\n");
    const Vec3 g = cfg.gravity;
    int frame = 0;
    AnatomyMechanics first{}, last{};
    bool have_first = false, finite = true;
    double ke_max = 0.0, total_max = -1e300, gap_max = 0.0, speed_max = 0.0, lowest = 1e30;
    body.set_substep_observer([&](int s) {
        const AnatomyMechanics m = body.mechanics(g);
        if (!have_first) { first = m; have_first = true; }
        last = m;
        finite = finite && m.finite;
        ke_max = std::max(ke_max, m.kinetic);
        total_max = std::max(total_max, m.kinetic + m.potential);
        gap_max = std::max(gap_max, m.max_joint_gap);
        speed_max = std::max(speed_max, m.max_speed);
        lowest = std::min(lowest, m.lowest);
        if (out)
            std::fprintf(out, "%d\t%d\t%.9g\t%.9g\t%.9g\t%.9g\t%.9g\t%.9g\t%.9g\t%.9g\t%.9g\t%.6f\t%.6f\t%.6f\t%.6g\t%.6g\t%.6g\t%.6f\n", frame, s, m.kinetic, m.potential,
                m.kinetic + m.potential, m.linear_momentum.x, m.linear_momentum.y, m.linear_momentum.z, m.angular_momentum.x, m.angular_momentum.y, m.angular_momentum.z,
                m.com.x, m.com.y, m.com.z, m.bond_gap_proxy, m.max_joint_gap, m.max_speed, m.lowest);
    });
    for (frame = 0; frame < o.frames; ++frame) body.step(dt, cfg);
    if (out) std::fclose(out);

    const double e0 = first.kinetic + first.potential;
    const Vec3 dp = last.linear_momentum - first.linear_momentum;
    const Vec3 dl = last.angular_momentum - first.angular_momentum;
    std::printf("articulated=%d segments=%d sheath=%d angle=%.0f spin=%.1f gravity=%d joints=%d legacy=%d stack=%.1f voxels=%zu fragments=%zu bone_joints=%zu components=%zu\n", o.articulated ? 1 : 0, o.segments, o.sheath, o.angle, o.spin,
        o.gravity ? 1 : 0, o.joints ? 1 : 0, o.legacy ? 1 : 0, o.stack, body.voxel_count(), body.bone_fragment_count(), body.bone_joint_count(), body.components().size());
    std::printf("  mass=%.4f kg  KE first=%.6g J  KE max=%.6g J  KE last=%.6g J  E first=%.6g  E max=%.6g  E last=%.6g\n", first.mass, first.kinetic, ke_max, last.kinetic, e0, total_max, last.kinetic + last.potential);
    std::printf("  |dP|=%.6g kg m/s (P first %.6g)  |dL|=%.6g kg m2/s (L first %.6g)  max joint gap=%.6g m  max speed=%.4g m/s  lowest=%.4f m  finite=%d  live bonds=%zu/%zu\n", length(dp),
        length(first.linear_momentum), length(dl), length(first.angular_momentum), gap_max, speed_max, lowest, finite ? 1 : 0, body.stats().live_bonds, body.stats().bonds);
    return 0;
}
