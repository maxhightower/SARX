// SARX-2 gate tests: rig import, anatomy binding, skin tracking error,
// damage on an animated bound body, resolution sweep.
//
// Thresholds (fixed before the first run, h = voxel size):
//   S2-B skin tracking error per region and clip:
//        RMS <= 0.25 h, p95 <= 0.50 h, max <= 2.0 h.
//        The binding quantises skin weights to voxel centres, so half a voxel
//        at p95 means the voxel body follows the authored skin to within its
//        own resolution; the max bound allows isolated creases (armpit, groin)
//        but not a voxel bound to the wrong limb (which gives errors of many
//        voxels in a posed frame).
//   S2-E determinism: two binds of the same input give the same digest.

#include "sarx/anatomical_runtime.hpp"
#include "sarx/rig_binding.hpp"
#include "sarx_test.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <set>

using namespace sarx;
using sarx_test::check;

namespace {

// S2-B quality thresholds are tallied separately so that the open gate is
// reported by its own CTest entry (--skin-gate) instead of hiding the
// results of the other gates.
int skin_exceed = 0, skin_checks = 0;
void quality(bool ok, const std::string& message) {
    ++skin_checks;
    if (!ok) {
        ++skin_exceed;
        std::printf("S2-B EXCEEDS  %s\n", message.c_str());
    }
}

const char* kSchemas[] = {"/assets/anatomy/quaternius_humanoid.json", "/assets/anatomy/sarx_brawler.json"};

Vec3 blend(const std::vector<JointTransform>& x, const std::array<std::uint16_t, 4>& j, const std::array<float, 4>& w, const Vec3& p) {
    Vec3 out{};
    double total = 0.0;
    for (int k = 0; k < 4; ++k) {
        if (w[static_cast<std::size_t>(k)] <= 0.0f || j[static_cast<std::size_t>(k)] >= x.size()) continue;
        out += x[j[static_cast<std::size_t>(k)]].apply(p) * static_cast<double>(w[static_cast<std::size_t>(k)]);
        total += w[static_cast<std::size_t>(k)];
    }
    return total > 0.0 ? out / total : p;
}

struct Stats { double rms{}, p95{}, max{}; std::size_t n{}; };
Stats stats_of(std::vector<double> e) {
    Stats s;
    s.n = e.size();
    if (e.empty()) return s;
    double sum = 0.0;
    for (const double v : e) sum += v * v;
    s.rms = std::sqrt(sum / static_cast<double>(e.size()));
    std::sort(e.begin(), e.end());
    s.p95 = e[std::min(e.size() - 1, static_cast<std::size_t>(0.95 * static_cast<double>(e.size())))];
    s.max = e.back();
    return s;
}

template <class F>
std::string error_of(F&& f) {
    try {
        f();
    } catch (const std::exception& e) {
        return e.what();
    }
    return {};
}

std::string replaced(std::string text, const std::string& from, const std::string& to) {
    const auto at = text.find(from);
    if (at == std::string::npos) return {};
    return text.replace(at, from.size(), to);
}

void test_invalid_inputs() {
    const std::string dir = sarx_test::root() + "/assets/anatomy";
    const std::string text = read_text_file(dir + "/quaternius_humanoid.json");
    struct Case { const char* what; std::string from, to; const char* expect; };
    const Case cases[] = {
        {"unknown region joint", "\"joints\": [\"pelvis\"]", "\"joints\": [\"pelvis_typo\"]", "pelvis_typo"},
        {"unsupported schema version", "\"version\": 1", "\"version\": 7", "version"},
        {"non-orthogonal dof axes", "{\"name\": \"waist_lateral\", \"axis\": [0, 0, 1]", "{\"name\": \"waist_lateral\", \"axis\": [1, 0, 1]", "orthogonal"},
        {"chain with unknown articulation", "\"articulations\": [\"left_hip\", \"left_knee\", \"left_ankle\"]", "\"articulations\": [\"left_hip\", \"left_kneee\"]", "left_kneee"},
        {"missing rig file", "assets/quaternius/character.glb", "assets/quaternius/missing_character.glb", "missing_character.glb"},
        {"unknown root joint", "\"root_joint\": \"pelvis\"", "\"root_joint\": \"hips\"", "hips"},
    };
    for (const Case& c : cases) {
        const std::string doc = replaced(text, c.from, c.to);
        check(!doc.empty(), std::string("fixture text for '") + c.what + "' found in the schema");
        if (doc.empty()) continue;
        const std::string err = error_of([&] {
            const AnatomySchema schema = parse_anatomy_schema(Json::parse(doc), sarx_test::root());
            const RigAsset rig = load_schema_rig(schema);
            (void)bind_rig_anatomy(rig, schema);
        });
        check(!err.empty(), std::string(c.what) + " must be rejected");
        check(err.find(c.expect) != std::string::npos, std::string(c.what) + ": error should name '" + c.expect + "', got: " + err);
        std::printf("S2-A invalid  %-34s -> %s\n", c.what, err.substr(0, 110).c_str());
    }
    const std::string malformed = error_of([&] { (void)parse_anatomy_schema(Json::parse("{\"schema\": \"sarx.anatomy\", "), dir); });
    check(!malformed.empty(), "truncated JSON must be rejected");
}

void test_rig(const std::string& schema_path) {
    const AnatomySchema schema = load_anatomy_schema(schema_path);
    const RigAsset rig = load_schema_rig(schema);
    const BoundAnatomy bound = bind_rig_anatomy(rig, schema);
    const BoundAnatomy again = bind_rig_anatomy(rig, schema);
    const double h = schema.voxel_size;
    std::printf("S2-A import   %-20s joints=%zu tris=%zu voxels=%zu mass=%.1fkg digest=%s open_edges=%zu off_skeleton=%zu\n", schema.name.c_str(),
                rig.joints.size(), rig.indices.size() / 3, bound.report.voxels, bound.report.mass, hex64(bound.report.digest).c_str(),
                bound.report.mesh.open_edges, bound.report.joints_off_skeleton.size());
    check(bound.report.digest == again.report.digest, schema.name + ": binding digest must be deterministic");
    check(bound.report.joints_off_skeleton.empty(), schema.name + ": every mapped bone must be on the skeleton");
    check(bound.report.max_weight_sum_error < 1e-5, schema.name + ": voxel weights must be normalised");
    check(bound.articulations.size() >= 11 && bound.chains.size() == 4, schema.name + ": articulations and chains resolved from the schema");

    // ---- neighbouring limbs must not share attachment ---------------------
    AnatomicalRuntime runtime(bound);
    const AnatomyBody& body = runtime.body();
    std::vector<int> limb(rig.joints.size(), -1), lower(rig.joints.size(), -1);
    for (std::size_t c = 0; c < bound.chains.size(); ++c) {
        const int base = bound.articulations[static_cast<std::size_t>(bound.chains[c].articulations.front())].joint;
        const int second = bound.articulations[static_cast<std::size_t>(bound.chains[c].articulations[1])].joint;
        for (std::size_t j = 0; j < rig.joints.size(); ++j) {
            if (static_cast<int>(j) == base || rig.is_descendant(static_cast<int>(j), base)) limb[j] = static_cast<int>(c);
            if (static_cast<int>(j) == second || rig.is_descendant(static_cast<int>(j), second)) lower[j] = static_cast<int>(c);
        }
    }
    std::size_t shared_weights = 0, any_foreign = 0, fused_bonds = 0, lower_to_other = 0;
    for (std::uint32_t v = 0; v < body.voxel_count(); ++v) {
        // A voxel that belongs to one limb must carry no weight of another
        // (trunk voxels may legitimately blend both hips or both shoulders).
        const std::uint16_t primary = body.voxel_primary_joint(v);
        const int own = primary < limb.size() ? limb[primary] : -1;
        if (own < 0) continue;
        double foreign = 0.0;
        for (int k = 0; k < 4; ++k) {
            const std::uint16_t slot = body.voxel_joints(v)[static_cast<std::size_t>(k)];
            const int other = slot < limb.size() ? limb[slot] : -1;  // unused weight slots hold kNoJoint
            if (other >= 0 && other != own) foreign += body.voxel_weights(v)[static_cast<std::size_t>(k)];
        }
        if (foreign > 0.0) ++any_foreign;
        // Materially driven by another limb (authored blend weights at the
        // groin are small; a mis-bound voxel carries most of its weight there).
        if (foreign > 0.25) ++shared_weights;
    }
    for (std::size_t b = 0; b < body.bond_count(); ++b) {
        const int ja = body.voxel_primary_joint(body.bond_voxel_a(b)), jb = body.voxel_primary_joint(body.bond_voxel_b(b));
        const int la = limb[static_cast<std::size_t>(ja)], lb = limb[static_cast<std::size_t>(jb)];
        if (la >= 0 && lb >= 0 && la != lb) ++fused_bonds;
        // A forearm/shin voxel may only bond within its own limb.
        if ((lower[static_cast<std::size_t>(ja)] >= 0 && lb != lower[static_cast<std::size_t>(ja)])
            || (lower[static_cast<std::size_t>(jb)] >= 0 && la != lower[static_cast<std::size_t>(jb)]))
            ++lower_to_other;
    }
    std::printf("S2-B limbs    %-20s limb voxels with >25%% weight on another limb=%zu (any foreign weight: %zu), bonds between different limbs=%zu, distal-segment bonds leaving the limb=%zu\n",
                schema.name.c_str(), shared_weights, any_foreign, fused_bonds, lower_to_other);
    quality(shared_weights == 0, schema.name + ": no limb voxel may be materially (>25%) weighted to a different limb");
    check(fused_bonds == 0, schema.name + ": no bond may join two different limbs");
    check(lower_to_other == 0, schema.name + ": forearm/shin/hand/foot tissue must not bond to another body part");

    // ---- skin tracking error over rest + walk + idle + upper-body clip -------
    std::map<std::array<std::int32_t, 3>, std::uint32_t> cell_voxel;
    for (std::uint32_t v = 0; v < bound.desc.voxels.size(); ++v) cell_voxel[bound.desc.voxels[v].cell] = v;
    std::vector<std::int64_t> vertex_voxel(rig.rest_positions.size(), -1);
    std::size_t unmatched = 0;
    for (std::size_t i = 0; i < rig.rest_positions.size(); ++i) {
        const Vec3 p = rig.rest_positions[i];
        double best = 1e9;
        const std::array<std::int32_t, 3> c{static_cast<std::int32_t>(std::floor((p.x - bound.desc.origin.x) / h)),
                                            static_cast<std::int32_t>(std::floor((p.y - bound.desc.origin.y) / h)),
                                            static_cast<std::int32_t>(std::floor((p.z - bound.desc.origin.z) / h))};
        // A vertex is represented by the voxel whose cell contains it or, for
        // surface vertices just outside the occupied set, by a voxel whose
        // centre is within one voxel size. Vertices of features thinner than
        // the lattice (fingers, hair cards) have no voxel and are reported as
        // uncovered surface, not as tracking error.
        for (int dz = -1; dz <= 1; ++dz)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const auto it = cell_voxel.find({c[0] + dx, c[1] + dy, c[2] + dz});
                    if (it == cell_voxel.end()) continue;
                    double d = length(body.voxel_rest_center(it->second) - p);
                    if (d > h) continue;
                    // Where two body parts touch (inner thighs, armpit) the
                    // geometrically nearest voxel can belong to the other
                    // part: prefer voxels whose bone actually influences
                    // this vertex.
                    bool influenced = false;
                    for (int k = 0; k < 4; ++k)
                        influenced = influenced || (rig.vertex_weights[i][static_cast<std::size_t>(k)] > 0.0f
                            && rig.vertex_joints[i][static_cast<std::size_t>(k)] == body.voxel_primary_joint(it->second));
                    if (!influenced) d += 10.0;
                    if (d < best) { best = d; vertex_voxel[i] = it->second; }
                }
        if (vertex_voxel[i] < 0) ++unmatched;
    }
    {
        // Where the uncovered skin is (report only).
        std::map<std::string, std::pair<std::size_t, std::size_t>> by_region;
        for (std::size_t i = 0; i < rig.rest_positions.size(); ++i) {
            int top = 0;
            for (int k = 1; k < 4; ++k)
                if (rig.vertex_weights[i][static_cast<std::size_t>(k)] > rig.vertex_weights[i][static_cast<std::size_t>(top)]) top = k;
            const std::uint16_t r = bound.joint_region[rig.vertex_joints[i][static_cast<std::size_t>(top)]];
            auto& e = by_region[r == kNoRegion ? std::string("(unmapped)") : bound.region_names[r]];
            ++e.first;
            if (vertex_voxel[i] < 0) ++e.second;
        }
        std::printf("S2-B cover    %-20s uncovered vertices by region:", schema.name.c_str());
        for (const auto& [name, e] : by_region)
            if (e.second * 20 >= e.first && e.second > 0) std::printf(" %s %zu/%zu", name.c_str(), e.second, e.first);
        std::printf("\n");
    }
    const double coverage = 1.0 - static_cast<double>(unmatched) / static_cast<double>(rig.rest_positions.size());
    std::printf("S2-B cover    %-20s %.1f%% of mesh vertices are represented by a voxel within one voxel size\n", schema.name.c_str(), 100.0 * coverage);
    quality(coverage >= 0.85, schema.name + ": at least 85% of the skin vertices must be represented by the voxel body");
    struct ClipRole { const char* role; };
    double worst_rms = 0.0, worst_p95 = 0.0, worst_max = 0.0, worst_runtime = 0.0;
    for (const char* role : {"rest", "walk", "idle", "upper"}) {
        int clip = -1;
        double duration = 0.0;
        if (std::string(role) != "rest") {
            clip = rig.find_clip(schema.clip_for(role));
            check(clip >= 0, schema.name + ": schema clip role '" + role + "' resolves to a clip in the rig");
            if (clip < 0) continue;
            duration = rig.clips[static_cast<std::size_t>(clip)].duration;
        }
        std::vector<std::vector<double>> per_region(bound.region_names.size());
        const int samples = clip < 0 ? 1 : 8;
        for (int s = 0; s < samples; ++s) {
            const RigPose pose = clip < 0 ? rig_rest_pose(rig) : sample_rig_clip(rig, clip, duration * (s + 0.5) / samples);
            const std::vector<JointTransform> x = rig_skinning_transforms(rig, rig_world_transforms(rig, pose));
            for (std::size_t i = 0; i < rig.rest_positions.size(); ++i) {
                if (vertex_voxel[i] < 0) continue;
                const auto v = static_cast<std::uint32_t>(vertex_voxel[i]);
                const Vec3 p = rig.rest_positions[i];
                const Vec3 authored = blend(x, rig.vertex_joints[i], rig.vertex_weights[i], p);
                const Vec3 bound_pos = blend(x, body.voxel_joints(v), body.voxel_weights(v), p);
                per_region[bound.voxel_region[v]].push_back(length(authored - bound_pos));
            }
            if (s == samples / 2) {
                // The runtime must put its rig-driven voxels where the binding says.
                runtime.set_pose(x);
                runtime.snap_to_pose();
                for (std::uint32_t v = 0; v < body.voxel_count(); v += 7)
                    worst_runtime = std::max(worst_runtime, length(body.voxel_center(v) - blend(x, body.voxel_joints(v), body.voxel_weights(v), body.voxel_rest_center(v))));
            }
        }
        Stats clip_worst;
        std::string worst_region;
        for (std::size_t r = 0; r < per_region.size(); ++r) {
            const Stats st = stats_of(per_region[r]);
            if (st.n == 0) continue;
            if (st.p95 >= clip_worst.p95) { clip_worst.p95 = st.p95; worst_region = bound.region_names[r]; }
            clip_worst.rms = std::max(clip_worst.rms, st.rms);
            clip_worst.max = std::max(clip_worst.max, st.max);
            quality(st.rms <= 0.25 * h, schema.name + "/" + role + "/" + bound.region_names[r] + ": RMS skin error " + std::to_string(st.rms) + " m exceeds 0.25 h");
            quality(st.p95 <= 0.50 * h, schema.name + "/" + role + "/" + bound.region_names[r] + ": p95 skin error " + std::to_string(st.p95) + " m exceeds 0.5 h");
            quality(st.max <= 2.0 * h, schema.name + "/" + role + "/" + bound.region_names[r] + ": max skin error " + std::to_string(st.max) + " m exceeds 2 h");
        }
        std::printf("S2-B skin     %-20s %-5s worst region RMS=%.4f p95=%.4f (%s) max=%.4f m   [h=%.3f: limits %.4f / %.4f / %.4f]\n", schema.name.c_str(), role,
                    clip_worst.rms, clip_worst.p95, worst_region.c_str(), clip_worst.max, h, 0.25 * h, 0.5 * h, 2.0 * h);
        worst_rms = std::max(worst_rms, clip_worst.rms);
        worst_p95 = std::max(worst_p95, clip_worst.p95);
        worst_max = std::max(worst_max, clip_worst.max);
    }
    check(worst_runtime < 1e-4, schema.name + ": runtime voxel positions must match the bound skinning (error " + std::to_string(worst_runtime) + ")");

    // ---- S2-C: world-space damage on the animated body -------------------------
    const int walk = rig.find_clip(schema.clip_for("walk"));
    auto drive = [&](AnatomicalRuntime& rt, double t0, int frames) {
        for (int f = 0; f < frames; ++f) {
            rt.set_pose(rig_skinning_transforms(rig, rig_world_transforms(rig, sample_rig_clip(rig, walk, t0 + f / 60.0))));
            if (f == 0 && rt.tick() == 0) rt.snap_to_pose();
            rt.step(1.0 / 60.0);
        }
    };
    const int arm_chain = 3;  // schema order: legs then arms; the last chain is an arm
    const BoundArticulation& elbow = bound.articulations[static_cast<std::size_t>(bound.chains[arm_chain].articulations.back())];
    auto cut_at_forearm = [&](AnatomicalRuntime& rt, double radius) {
        // World-space cut through the current pose of the forearm.
        const auto x = rig_skinning_transforms(rig, rig_world_transforms(rig, sample_rig_clip(rig, walk, 0.25 + 19 / 60.0)));
        const Vec3 mid_rest = elbow.pivot + (elbow.distal_rest - elbow.pivot) * 0.5;
        const Vec3 a = x[static_cast<std::size_t>(elbow.joint)].apply(elbow.pivot), b = x[static_cast<std::size_t>(elbow.joint)].apply(elbow.distal_rest);
        CutDiskDamage d;
        d.center = x[static_cast<std::size_t>(elbow.joint)].apply(mid_rest);
        d.normal = normalized(b - a);
        d.radius = radius;
        return rt.apply_damage(AnatomyDamage::make_disk(d));
    };
    AnatomicalRuntime partial(bound), complete(bound);
    drive(partial, 0.25, 20);
    drive(complete, 0.25, 20);
    const auto rest_states = complete.region_states();
    const AnatomyDamageResult rp = cut_at_forearm(partial, 0.6 * h);
    const AnatomyDamageResult rc = cut_at_forearm(complete, 0.2);
    std::printf("S2-C damage   %-20s partial: parted=%zu islands=%zu | complete: parted=%zu islands=%zu released=%zu\n", schema.name.c_str(), rp.bonds_parted,
                rp.islands_created, rc.bonds_parted, rc.islands_created, rc.voxels_released);
    check(rp.bonds_parted > 0 && rp.islands_created == 0, schema.name + ": a partial cut parts bonds without separating the limb");
    check(rc.islands_created >= 1 && rc.voxels_released > 0, schema.name + ": a complete cut separates an island and revokes its rig control");
    check(rc.bonds_parted > rp.bonds_parted, schema.name + ": partial and complete cuts must differ");
    AnatomyIslandId loose = kNoAnatomyIsland;
    for (const auto& is : complete.islands())
        if (!is.rig_authoritative) loose = is.id;
    check(loose != kNoAnatomyIsland, schema.name + ": the severed piece is a distinct non-rig island");
    const AnatomyIsland* piece = complete.find_island(loose);
    const double speed0 = piece && piece->mass > 0.0 ? length(piece->linear_momentum) / piece->mass : 0.0;
    const std::vector<std::uint32_t> piece_voxels = complete.island_voxels(loose);
    const Vec3 before = piece ? piece->center_of_mass : Vec3{};
    drive(complete, 0.25 + 20 / 60.0, 40);
    drive(partial, 0.25 + 20 / 60.0, 40);
    piece = complete.find_island(loose);
    check(piece != nullptr, schema.name + ": the loose island keeps its identity");
    if (piece) {
        std::printf("S2-C loose    %-20s island %u: %zu voxels, speed at release %.2f m/s, fell %.3f m in 40 frames\n", schema.name.c_str(), loose, piece->voxels, speed0,
                    before.y - piece->center_of_mass.y);
        check(before.y - piece->center_of_mass.y > 0.05, schema.name + ": the loose piece falls under gravity instead of following the rig");
        check(speed0 > 0.02, schema.name + ": the loose piece inherits the motion of the animated limb");
    }
    std::size_t reattached = 0;
    for (const auto v : piece_voxels) reattached += complete.voxel_attached(v) ? 1 : 0;
    check(reattached == 0, schema.name + ": severed voxels never regain rig control");
    check(partial.islands().size() == 1 || partial.rig_island() == partial.islands().front().id, schema.name + ": a partial cut leaves the body in one piece");
    // Unrelated regions: identical rest cell ids and tissue histograms.
    std::size_t unrelated = 0;
    for (std::size_t r = 0; r < rest_states.size(); ++r) {
        const std::string& name = bound.region_names[r];
        bool on_arm = false;
        for (const auto cr : bound.chains[arm_chain].contact_regions) on_arm = on_arm || cr == r;
        for (const int ai : bound.chains[arm_chain].articulations) on_arm = on_arm || bound.joint_region[static_cast<std::size_t>(bound.articulations[static_cast<std::size_t>(ai)].joint)] == r;
        if (on_arm) continue;
        ++unrelated;
        const auto& now = complete.region_states()[r];
        check(now.alive_voxels == rest_states[r].alive_voxels && now.alive_by_tissue == rest_states[r].alive_by_tissue && now.attached_voxels == rest_states[r].attached_voxels,
              schema.name + ": unrelated region '" + name + "' must keep its voxels, tissue histogram and attachment");
    }
    check(unrelated >= 10, schema.name + ": unrelated-region audit covers the rest of the body");
}

void test_resolution_sweep() {
    for (const char* rel : kSchemas) {
        for (const double h : {0.05, 0.03, 0.02}) {
            AnatomySchema schema = load_anatomy_schema(sarx_test::root() + rel);
            schema.voxel_size = h;
            const RigAsset rig = load_schema_rig(schema);
            const auto t0 = std::chrono::steady_clock::now();
            BoundAnatomy a, b;
            const std::string rejected = error_of([&] { a = bind_rig_anatomy(rig, schema); b = bind_rig_anatomy(rig, schema); });
            if (!rejected.empty()) {
                // A resolution too coarse for the schema is refused, not bound wrongly.
                std::printf("S2-E sweep    %-20s h=%.3f REJECTED: %s\n", schema.name.c_str(), h, rejected.c_str());
                check(h >= 0.05, schema.name + ": only the 5 cm lattice may be too coarse to bind (" + rejected + ")");
                continue;
            }
            const double ms = 0.5 * std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            AnatomicalRuntime rt(a);
            const std::size_t bytes = a.desc.voxels.size() * (sizeof(AnatomyVoxelDesc) + 8 * 9 * sizeof(float)) + rt.body().bond_count() * 40;
            std::printf("S2-E sweep    %-20s h=%.3f voxels=%6zu bonds=%7zu mass=%6.1fkg bind=%7.1fms est_state=%5.1fMB digest=%s off_skeleton=%zu\n", schema.name.c_str(), h,
                        a.report.voxels, rt.body().bond_count(), a.report.mass, ms, static_cast<double>(bytes) / 1.0e6, hex64(a.report.digest).c_str(),
                        a.report.joints_off_skeleton.size());
            check(a.report.digest == b.report.digest, schema.name + ": import hash must be deterministic at h=" + std::to_string(h));
            check(a.report.voxels > 300, schema.name + ": body is populated at h=" + std::to_string(h));
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    const bool skin_gate = argc > 1 && std::string(argv[1]) == "--skin-gate";
    if (!skin_gate) test_invalid_inputs();
    for (const char* rel : kSchemas) test_rig(sarx_test::root() + rel);
    if (skin_gate) {
        std::printf("S2-B GATE: %s (%d of %d quality thresholds exceeded)\n", skin_exceed == 0 ? "PASS" : "FAIL", skin_exceed, skin_checks);
        return skin_exceed == 0 ? 0 : 1;
    }
    test_resolution_sweep();
    std::printf("S2-B quality thresholds exceeded: %d of %d (enforced by the sarx_s2b_skin_error_gate test)\n", skin_exceed, skin_checks);
    return sarx_test::finish("SARX-2 rig binding tests");
}
