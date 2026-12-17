// SARX-1 gate tests for the unified anatomical runtime (S1-C) and the
// fail-closed anatomy snapshot contract.

#include "sarx/anatomical_runtime.hpp"
#include "sarx/motion_viability.hpp"
#include "sarx/runtime_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

using namespace sarx;

namespace {

int failures = 0;

void check(bool condition, const std::string& message) {
    if (!condition) {
        ++failures;
        std::cerr << "FAIL: " << message << '\n';
    }
}

constexpr double kDt = 1.0 / 60.0;
constexpr double kWalkSpeed = 1.2;  // m/s along +z

struct Fixture {
    AnatomyDesc desc;
    HumanoidRegionTable regions;
    std::vector<Vec3> rest;
};

Fixture make_fixture() {
    Fixture f;
    HumanoidAnatomySpec spec;
    spec.voxel_size = 0.03;
    f.desc = build_humanoid_anatomy(spec);
    f.regions = humanoid_anatomy_regions(f.desc);
    f.rest = humanoid_anatomy_joint_rest_positions();
    return f;
}

std::vector<JointTransform> pose_at(int frame) {
    const double t = frame * kDt;
    return humanoid_anatomy_pose(t * 6.0, 1.0, Vec3{0.0, 0.0, kWalkSpeed * t});
}

// Left upper-arm mid point in the current pose, and the arm axis.
void arm_cut(const Fixture& f, const std::vector<JointTransform>& pose, Vec3& center, Vec3& axis) {
    const int shoulder = 5, elbow = 6;
    const Vec3 a = pose[shoulder].apply(f.rest[shoulder]);
    const Vec3 b = pose[shoulder].apply(f.rest[elbow]);
    center = (a + b) * 0.5;
    axis = normalized(b - a);
}

struct RunResult {
    std::uint64_t topology_digest{};
    std::uint64_t state_digest{};
    std::vector<AnatomyEvent> events;
    AnatomyDamageResult damage;
    AnatomyIslandId rig_island{};
    AnatomyIslandId loose_island{};
    Vec3 loose_velocity_at_cut{};
    double loose_mass{};
    double loose_height_at_cut{};
    double loose_height_end{};
    std::size_t reattached{};
    std::size_t loose_rig_driven{};
    bool mass_conserved{false};
    std::vector<AnatomyRegionState> regions_before;
    std::vector<AnatomyRegionState> regions_after;
};

RunResult run(const Fixture& f, unsigned threads, int pose_substeps, bool legacy_command) {
    AnatomicalRuntimeConfig cfg;
    cfg.step.threads = threads;
    cfg.pose_substeps = pose_substeps;
    AnatomicalRuntime rt(f.desc, f.regions.region_names, f.regions.joint_region, cfg);
    rt.set_pose(pose_at(0));
    rt.snap_to_pose();

    RunResult out;
    int frame = 0;
    for (; frame < 20; ++frame) {
        rt.set_pose(pose_at(frame + 1));
        rt.step(kDt);
    }
    out.regions_before = rt.region_states();
    out.rig_island = rt.rig_island();

    Vec3 center, axis;
    arm_cut(f, pose_at(frame), center, axis);
    if (legacy_command) {
        DamageCommand cmd;
        cmd.kind = DamageCommandKind::PlaneCut;
        cmd.plane_cut.center = center;
        cmd.plane_cut.normal = axis;
        cmd.plane_cut.radius = 0.085;
        cmd.plane_cut.energy = 1.0e4;
        out.damage = rt.apply_damage(cmd);
    } else {
        CutDiskDamage disk;
        disk.center = center;
        disk.normal = axis;
        disk.radius = 0.085;
        out.damage = rt.apply_damage(AnatomyDamage::make_disk(disk));
    }
    out.regions_after = rt.region_states();

    std::vector<std::uint32_t> loose;
    for (const auto& island : rt.islands()) {
        if (island.id == rt.rig_island()) continue;
        if (out.loose_island == kNoAnatomyIsland || island.mass > out.loose_mass) {
            out.loose_island = island.id;
            out.loose_mass = island.mass;
            out.loose_velocity_at_cut = island.mass > 0.0 ? island.linear_momentum / island.mass : Vec3{};
            out.loose_height_at_cut = island.center_of_mass.y;
        }
    }
    loose = rt.island_voxels(out.loose_island);
    double mass = 0.0;
    for (const auto& island : rt.islands()) mass += island.mass;
    out.mass_conserved = std::fabs(mass - rt.body().total_mass()) < 1e-6 * rt.body().total_mass();

    for (; frame < 60; ++frame) {
        rt.set_pose(pose_at(frame + 1));
        rt.step(kDt);
        for (const std::uint32_t v : loose) {
            if (rt.body().voxel_alive(v) && rt.island_of_voxel(v) == rt.rig_island()) ++out.reattached;
            if (rt.body().voxel_rig_enabled(v)) ++out.loose_rig_driven;
        }
    }
    if (const AnatomyIsland* island = rt.find_island(out.loose_island)) out.loose_height_end = island->center_of_mass.y;
    out.events = rt.events();
    out.topology_digest = rt.topology_digest();
    out.state_digest = rt.state_digest();

    // Snapshot must be valid JSON carrying the complete region list.
    const Json snap = Json::parse(rt.snapshot().dump());
    check(snap.at("regions").items().size() == f.regions.region_names.size(), "snapshot lists every region");
    check(snap.at("islands").items().size() == rt.islands().size(), "snapshot lists every island");
    return out;
}

void test_single_entity_damage_transaction() {
    const Fixture f = make_fixture();
    const RunResult r = run(f, 1, 1, false);

    check(r.damage.bonds_parted > 8, "geometry cut parts bonds in the limb");
    check(r.damage.islands_created >= 1, "cut creates a detached island");
    check(r.loose_island != kNoAnatomyIsland && r.loose_island != r.rig_island, "detached island has its own id");
    check(r.rig_island == 1, "largest child keeps the original island id");
    check(r.loose_mass > 0.5, "detached island carries real mass");

    bool split_event = false, lost_event = false, damage_event = false;
    for (const auto& e : r.events) {
        if (e.kind == AnatomyEventKind::DamageApplied && e.command_id == r.damage.command_id) damage_event = true;
        if (e.kind == AnatomyEventKind::IslandSplit && e.island == r.loose_island) {
            split_event = e.parent == r.rig_island && e.command_id == r.damage.command_id;
        }
        if (e.kind == AnatomyEventKind::RegionLost) lost_event = true;
    }
    check(damage_event, "damage command is in the event stream");
    check(split_event, "island split records parent island and causing command");
    check(lost_event, "distal region loss is reported");
    for (std::size_t i = 1; i < r.events.size(); ++i)
        check(r.events[i].id == r.events[i - 1].id + 1, "event ids are contiguous and ordered");

    // Momentum: the severed part leaves with the walking body's velocity.
    check(std::fabs(r.loose_velocity_at_cut.z - kWalkSpeed) < 0.9, "detached island inherits forward momentum");
    check(r.mass_conserved, "island masses sum to the body mass");
    check(r.loose_height_end < r.loose_height_at_cut - 0.3, "detached island falls under gravity");
    check(r.reattached == 0, "detached voxels never rejoin the rig island");
    check(r.loose_rig_driven == 0, "detached voxels never regain rig drive");

    // Regions: forearm + hand lost, upper arm partly detached, others intact.
    const int forearm = 6, hand = 7, upper = 5;
    check(r.regions_after[forearm].condition == RegionCondition::Lost, "forearm region is lost");
    check(r.regions_after[hand].condition == RegionCondition::Lost, "hand region is lost");
    check(r.regions_after[upper].condition == RegionCondition::PartlyDetached, "cut region is partly detached");
    for (std::size_t i = 0; i < r.regions_after.size(); ++i) {
        if (static_cast<int>(i) == forearm || static_cast<int>(i) == hand || static_cast<int>(i) == upper) continue;
        const auto& a = r.regions_after[i];
        const auto& b = r.regions_before[i];
        check(a.attached_voxels == b.attached_voxels && a.live_bonds == b.live_bonds
                  && a.alive_voxels == b.alive_voxels && a.bond_condition == b.bond_condition,
              "unrelated region '" + a.name + "' is untouched by the cut");
    }
}

void test_deterministic_replay_and_thread_parity() {
    const Fixture f = make_fixture();
    const RunResult a = run(f, 1, 1, false);
    const RunResult b = run(f, 1, 1, false);
    const RunResult c = run(f, 4, 1, false);
    check(a.topology_digest == b.topology_digest && a.state_digest == b.state_digest, "replay reproduces the state digest");
    check(a.events.size() == b.events.size(), "replay reproduces the event count");
    for (std::size_t i = 0; i < std::min(a.events.size(), b.events.size()); ++i)
        check(a.events[i].id == b.events[i].id && a.events[i].kind == b.events[i].kind
                  && a.events[i].island == b.events[i].island && a.events[i].count == b.events[i].count
                  && a.events[i].tick == b.events[i].tick,
              "replay reproduces event " + std::to_string(i));
    check(a.state_digest == c.state_digest, "worker count does not change the result");
}

void test_legacy_command_and_pose_substeps() {
    const Fixture f = make_fixture();
    const RunResult native = run(f, 1, 1, false);
    const RunResult legacy = run(f, 1, 1, true);
    check(legacy.damage.islands_created >= 1, "legacy DamageCommand plane cut severs the limb");
    check(legacy.loose_mass > 0.9 * native.loose_mass && legacy.loose_mass < 1.1 * native.loose_mass,
          "legacy and native cut commands agree on the severed mass");
    const RunResult sub = run(f, 1, 3, false);
    check(sub.damage.islands_created >= 1 && sub.reattached == 0, "interpolated pose sub-targets keep the same semantics");
    check(std::fabs(sub.loose_velocity_at_cut.z - kWalkSpeed) < 0.9, "pose interpolation keeps momentum hand-off");

    JointTransform a, b = affine_from_rotation(axis_angle({0, 0, 1}, 1.0), {0, 1, 0});
    const JointTransform mid = interpolate_joint_transform(a, b, 0.5);
    const Rotation r = affine_rotation(mid);
    check(std::fabs(2.0 * std::acos(std::clamp(r.w, -1.0, 1.0)) - 0.5) < 1e-6, "joint transforms interpolate by slerp");
}

void test_partial_damage_is_not_severance() {
    const Fixture f = make_fixture();
    AnatomicalRuntime rt(f.desc, f.regions.region_names, f.regions.joint_region);
    rt.set_pose(pose_at(0));
    rt.snap_to_pose();
    Vec3 center, axis;
    arm_cut(f, pose_at(0), center, axis);
    BladeStroke shallow;
    const Vec3 side = normalized(cross(axis, Vec3{0, 0, 1}));
    shallow.poses = {{center + Vec3{0, 0, 0.12} - side * 0.1, center + Vec3{0, 0, 0.12} + side * 0.1},
                     {center + Vec3{0, 0, 0.0} - side * 0.1, center + Vec3{0, 0, 0.0} + side * 0.1}};
    shallow.energy = 25.0;  // lodges
    const std::uint64_t rev = rt.revision();
    const AnatomyDamageResult r = rt.apply_damage(AnatomyDamage::make_blade(shallow));
    check(r.bonds_parted > 0, "shallow blade parts some bonds");
    check(r.lodged, "under-powered blade lodges");
    check(r.islands_created == 0, "partial cut does not create an island");
    check(rt.revision() > rev, "partial damage still advances the anatomy revision");
    check(rt.region_states()[5].condition == RegionCondition::Damaged, "partially cut region reports Damaged, not Lost");
    check(rt.region_states()[6].condition == RegionCondition::Intact, "distal region stays intact and attached");
}

void test_availability_is_complete_and_fail_closed() {
    const Fixture f = make_fixture();
    AnatomicalRuntime rt(f.desc, f.regions.region_names, f.regions.joint_region);
    const auto anatomy = rt.anatomy_availability();
    check(anatomy.size() == f.regions.region_names.size(), "availability lists every region");
    for (const auto& a : anatomy) check(a.total_voxels > 0 && a.attached_fraction() == 1.0, "intact region '" + a.region + "' is fully attached");

    MotionCapability cap;
    cap.motion_id = "needs_tail";
    cap.required_regions = {{anatomy.front().region, 0.5}, {"tail", 0.5}};
    const MotionViabilityResult res = evaluate_motion_viability(cap, anatomy);
    check(res.state == MotionViability::Invalid, "a region missing from the snapshot never grants a capability");
    check(res.unknown_regions.size() == 1 && res.unknown_regions.front() == "tail", "unknown region is reported as unknown");

    AnatomicalAvailability empty;
    empty.region = "empty";
    check(empty.attached_fraction() == 0.0, "a zero-voxel region is not 'fully attached'");
}

void test_backend_contract() {
    // The same consumer code drives the canonical anatomy backend and the
    // legacy reference Body backend through one contract.
    const Fixture f = make_fixture();
    AnatomicalRuntime anatomy(f.desc, f.regions.region_names, f.regions.joint_region);
    anatomy.set_pose(pose_at(0));
    anatomy.snap_to_pose();
    HumanoidRuntime legacy = build_humanoid_runtime();
    define_humanoid_regions(legacy.runtime, legacy.bones);

    AnatomyRuntimeBackend a(anatomy);
    LegacyRuntimeBackend b(legacy.runtime);
    for (RuntimeBackend* backend : {static_cast<RuntimeBackend*>(&a), static_cast<RuntimeBackend*>(&b)}) {
        check(std::string(backend->backend_name()).size() > 0, "backend reports a name");
        const BackendSummary before = backend->summary();
        check(before.islands == 1 && before.rig_authoritative_islands == 1, std::string(backend->backend_name()) + ": starts as one rig island");
        const auto regions = backend->anatomy();
        check(!regions.empty(), std::string(backend->backend_name()) + ": exposes anatomical regions");
        for (const auto& r : regions) check(r.total_voxels > 0, std::string(backend->backend_name()) + ": region '" + r.region + "' is populated");
        backend->step(kDt);
        check(backend->summary().steps == before.steps + 1, std::string(backend->backend_name()) + ": step advances the tick");
    }
    // A plane cut through the left upper arm splits both backends.
    {
        Vec3 center, axis;
        arm_cut(f, pose_at(0), center, axis);
        DamageCommand cmd;
        cmd.kind = DamageCommandKind::PlaneCut;
        cmd.plane_cut.center = center;
        cmd.plane_cut.normal = axis;
        cmd.plane_cut.radius = 0.085;
        cmd.plane_cut.energy = 1.0e4;
        const BackendDamageSummary r = a.apply_damage(cmd);
        check(r.broken > 0 && a.summary().islands >= 2, "anatomy backend: legacy command splits an island");
        check(a.summary().rig_authoritative_islands == 1, "anatomy backend: exactly one island keeps rig authority");
    }
}

} // namespace

int main() {
    test_single_entity_damage_transaction();
    test_deterministic_replay_and_thread_parity();
    test_legacy_command_and_pose_substeps();
    test_partial_damage_is_not_severance();
    test_availability_is_complete_and_fail_closed();
    test_backend_contract();
    if (failures > 0) {
        std::cerr << failures << " unified runtime test(s) failed.\n";
        return EXIT_FAILURE;
    }
    std::cout << "SARX-1 unified runtime tests passed.\n";
    return EXIT_SUCCESS;
}
