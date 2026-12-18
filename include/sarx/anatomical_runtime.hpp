#pragma once

// AnatomicalRuntime: the canonical SARX runtime entity (SARX-1).
//
// One AnatomicalRuntime owns exactly one sarx::AnatomyBody (the V0.5 layered
// voxel body). That body is the single physical authority for the entity:
// damage, topology, rig authority, momentum and appearance are all read from
// it. The runtime adds the bookkeeping the legacy consumer facade
// (sarx::CharacterRuntime, kept for the XPBD/tet reference backend) provides,
// with the same semantics:
//
//   - world-space damage commands (native anatomy commands and the legacy
//     sarx::DamageCommand), applied as one transaction,
//   - stable island identifiers (largest child keeps the parent id; ties are
//     broken by lowest rest voxel id), parent + causing event recorded,
//   - a monotonically numbered event stream and a replayable command log,
//   - complete anatomical region state (never a partial list),
//   - skeletal-support based rig authority: tissue hanging off bone that has
//     lost its skeletal path to the root is released to physics for good,
//   - a machine-readable snapshot.
//
// Identities (all persistent, never reused):
//   voxel id      = rest-space cell/material id (index into the description)
//   particle id   = voxel id * 8 + corner
//   bond id       = index into the rest bond list
//   island id     = stable component id managed here (0 = none/destroyed)
//   region id     = index into region_names()
//   joint id      = index into the original rig joint list
// Nothing here can re-attach a voxel, restore a bond or return rig authority.

#include "sarx/anatomy.hpp"
#include "sarx/damage.hpp"
#include "sarx/json.hpp"
#include "sarx/rig_binding.hpp"
#include "sarx/voxel_character.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace sarx {

using AnatomyIslandId = std::uint32_t;
inline constexpr AnatomyIslandId kNoAnatomyIsland = 0;

struct AnatomicalRuntimeConfig {
    AnatomyStepConfig step{};
    AnatomySimMode mode{AnatomySimMode::Hybrid};
    // Joules represented by one unit of legacy DamageCommand energy.
    double legacy_energy_joules{400.0};
    // Number of interpolated pose sub-targets per step (>= 1). Joint
    // rotations are slerped, so rig-driven tissue keeps a continuous velocity
    // across the step and hands that momentum to anything that detaches.
    int pose_substeps{1};
};

enum class AnatomyDamageKind : std::uint8_t { Blade, Bullet, CutDisk, Crush, Strain };

struct CutDiskDamage {
    Vec3 center{};
    Vec3 normal{0, 1, 0};
    double radius{0.1};
    double energy{1.0e6};  // joules available to part bonds
    double sharpness{1.0};
    // Optional in-plane direction of travel (energy-ordered when it runs out).
    Vec3 travel{};
};

struct CrushDamage {
    Vec3 center{};
    double radius{0.06};
    double energy{200.0};  // joules, spread over bonds inside the sphere
    // Voxels whose centre lies within core_fraction * radius are destroyed.
    double core_fraction{0.0};
    Vec3 impulse{};  // total momentum delivered to the struck tissue (kg m/s)
};

struct AnatomyDamage {
    AnatomyDamageKind kind{AnatomyDamageKind::Blade};
    BladeStroke blade{};
    BulletShot bullet{};
    CutDiskDamage disk{};
    CrushDamage crush{};

    [[nodiscard]] static AnatomyDamage make_blade(const BladeStroke& s) { AnatomyDamage d; d.kind = AnatomyDamageKind::Blade; d.blade = s; return d; }
    [[nodiscard]] static AnatomyDamage make_bullet(const BulletShot& s) { AnatomyDamage d; d.kind = AnatomyDamageKind::Bullet; d.bullet = s; return d; }
    [[nodiscard]] static AnatomyDamage make_disk(const CutDiskDamage& s) { AnatomyDamage d; d.kind = AnatomyDamageKind::CutDisk; d.disk = s; return d; }
    [[nodiscard]] static AnatomyDamage make_crush(const CrushDamage& s) { AnatomyDamage d; d.kind = AnatomyDamageKind::Crush; d.crush = s; return d; }
    [[nodiscard]] static AnatomyDamage make_strain() { AnatomyDamage d; d.kind = AnatomyDamageKind::Strain; return d; }
};

struct AnatomyDamageResult {
    std::uint64_t command_id{};
    std::size_t bonds_parted{};
    std::size_t bonds_damaged{};
    std::size_t voxels_destroyed{};
    std::array<std::size_t, kTissueCount> parted_by_tissue{};
    double energy_spent{};
    bool lodged{false};
    bool exited{false};
    std::size_t islands_created{};
    std::size_t voxels_released{};  // lost rig authority in this transaction
    std::uint64_t first_event{};    // ids [first_event, last_event] belong to this command
    std::uint64_t last_event{};
};

enum class AnatomyEventKind : std::uint8_t {
    DamageApplied,
    IslandSplit,
    RigRevoked,
    RegionLost,
    Tear,
    RigReacquired,
};
[[nodiscard]] const char* anatomy_event_kind_name(AnatomyEventKind kind);

struct AnatomyEvent {
    std::uint64_t id{};
    std::uint64_t tick{};
    std::uint64_t command_id{};  // 0 for events raised by simulation (tears)
    AnatomyEventKind kind{AnatomyEventKind::DamageApplied};
    AnatomyIslandId island{kNoAnatomyIsland};
    AnatomyIslandId parent{kNoAnatomyIsland};
    std::uint16_t region{kNoRegion};
    std::size_t count{};
    Vec3 position{};
};

struct AnatomyIsland {
    AnatomyIslandId id{kNoAnatomyIsland};
    AnatomyIslandId parent{kNoAnatomyIsland};
    std::uint64_t created_by_event{};
    std::uint64_t created_at_tick{};
    bool rig_authoritative{false};
    std::size_t voxels{};
    std::uint32_t lowest_voxel{};
    double mass{};
    Vec3 center_of_mass{};
    Vec3 linear_momentum{};
    Vec3 bounds_min{};
    Vec3 bounds_max{};
};

enum class RegionCondition : std::uint8_t { Intact, Damaged, PartlyDetached, Lost };
[[nodiscard]] const char* region_condition_name(RegionCondition c);

struct AnatomyRegionState {
    std::string name;
    std::size_t total_voxels{};
    std::size_t alive_voxels{};
    // Alive, in the rig-authoritative island and still rig-driven.
    std::size_t attached_voxels{};
    double rest_mass{};
    double attached_mass{};
    std::size_t total_bonds{};
    std::size_t live_bonds{};
    // Mean remaining hit-point fraction over the region's rest bonds.
    double bond_condition{1.0};
    std::array<std::size_t, kTissueCount> alive_by_tissue{};
    std::vector<AnatomyIslandId> islands;
    RegionCondition condition{RegionCondition::Intact};

    [[nodiscard]] double attached_fraction() const {
        return total_voxels > 0 ? static_cast<double>(attached_voxels) / static_cast<double>(total_voxels) : 0.0;
    }
};

struct AnatomyCommandLogEntry {
    std::uint64_t command_id{};
    std::uint64_t tick{};
    AnatomyDamage command{};
};

class AnatomicalRuntime {
public:
    AnatomicalRuntime() = default;
    // Canonical path: a rig bound by bind_rig_anatomy().
    explicit AnatomicalRuntime(const BoundAnatomy& bound, AnatomicalRuntimeConfig config = {});
    // Any AnatomyDesc with an explicit joint -> region table (one entry per
    // joint; kNoRegion entries fall back to region 0).
    AnatomicalRuntime(const AnatomyDesc& desc, std::vector<std::string> region_names,
                      std::vector<std::uint16_t> joint_region, AnatomicalRuntimeConfig config = {});

    // ---- pose / stepping -------------------------------------------------
    // Rest->current joint transforms to reach by the end of the next step().
    void set_pose(const std::vector<JointTransform>& joints);
    // Teleport to the current pose target (initialisation only).
    void snap_to_pose();
    void step(double dt);
    // Whole-entity passive mode (death / fall): every voxel is simulated.
    void release_rig();
    // SARX-4R6: see AnatomyBody::reacquire_rig. `pose` is the measured pose to start from.
    void reacquire_rig(const std::vector<JointTransform>& pose, double blend_time);
    [[nodiscard]] bool measured_joint_transform(std::uint16_t joint, JointTransform& out) { return body_.physical_joint_transform(joint, out); }
    [[nodiscard]] std::uint64_t tick() const { return tick_; }

    // ---- damage (transactional) -----------------------------------------
    AnatomyDamageResult apply_damage(const AnatomyDamage& command);
    // Legacy consumer command (capsule / plane cut / sphere / strain).
    AnatomyDamageResult apply_damage(const DamageCommand& command);

    // ---- topology ----------------------------------------------------------
    [[nodiscard]] const std::vector<AnatomyIsland>& islands() const { return islands_; }
    [[nodiscard]] const AnatomyIsland* find_island(AnatomyIslandId id) const;
    [[nodiscard]] AnatomyIslandId island_of_voxel(std::uint32_t voxel) const { return voxel_island_[voxel]; }
    [[nodiscard]] AnatomyIslandId rig_island() const { return rig_island_; }
    [[nodiscard]] std::vector<std::uint32_t> island_voxels(AnatomyIslandId id) const;
    [[nodiscard]] const std::vector<AnatomyEvent>& events() const { return events_; }
    [[nodiscard]] const std::vector<AnatomyCommandLogEntry>& command_log() const { return command_log_; }
    // Incremented whenever material state, connectivity or authority changed.
    [[nodiscard]] std::uint64_t revision() const { return revision_; }

    // ---- anatomy -------------------------------------------------------------
    [[nodiscard]] const std::vector<std::string>& region_names() const { return region_names_; }
    [[nodiscard]] int find_region(const std::string& name) const;
    [[nodiscard]] std::uint16_t voxel_region(std::uint32_t voxel) const { return voxel_region_[voxel]; }
    [[nodiscard]] const std::vector<AnatomyRegionState>& region_states() const { return regions_; }
    [[nodiscard]] const AnatomyRegionState& region_state(const std::string& name) const;
    // Complete availability list (every region, always) for the M2 planners.
    [[nodiscard]] std::vector<AnatomicalAvailability> anatomy_availability() const;
    // True when the voxel is alive, in the rig island and rig-driven.
    [[nodiscard]] bool voxel_attached(std::uint32_t voxel) const;

    // ---- physical authority ---------------------------------------------------
    [[nodiscard]] const AnatomyBody& body() const { return body_; }
    // Mutable access for grabs/strain fixtures. Topology changed through the
    // body directly is picked up at the next step() or apply_damage().
    [[nodiscard]] AnatomyBody& body_mut() { return body_; }
    [[nodiscard]] const AnatomicalRuntimeConfig& config() const { return config_; }
    [[nodiscard]] AnatomicalRuntimeConfig& config() { return config_; }

    // ---- diagnostics -----------------------------------------------------------
    [[nodiscard]] Json snapshot() const;
    // Digest of physical state, island ids and the event stream.
    [[nodiscard]] std::uint64_t state_digest() const;
    // Digest of topology + events only (no particle positions).
    [[nodiscard]] std::uint64_t topology_digest() const;

private:
    void init(std::vector<std::string> region_names, std::vector<std::uint16_t> joint_region);
    void sync_topology(std::uint64_t command_id, const Vec3& position);
    void refresh_skeletal_support(std::uint64_t command_id);
    void refresh_islands_kinematics();
    void refresh_regions(std::uint64_t command_id);
    AnatomyEvent& emit(AnatomyEventKind kind, std::uint64_t command_id);

    AnatomyBody body_;
    AnatomicalRuntimeConfig config_{};
    std::vector<std::string> region_names_;
    std::vector<std::uint16_t> voxel_region_;
    std::vector<AnatomyRegionState> regions_;
    std::vector<std::uint8_t> region_lost_reported_;
    // Bone voxels connected to the root bone in the rest anatomy.
    std::vector<std::uint8_t> rest_skeletal_;

    std::vector<AnatomyIsland> islands_;
    std::vector<AnatomyIslandId> voxel_island_;
    AnatomyIslandId next_island_id_{1};
    AnatomyIslandId rig_island_{kNoAnatomyIsland};

    std::vector<AnatomyEvent> events_;
    std::vector<AnatomyCommandLogEntry> command_log_;
    std::uint64_t next_event_id_{1};
    std::uint64_t next_command_id_{1};
    std::uint64_t tick_{0};
    std::uint64_t revision_{0};
    std::uint64_t seen_topology_revision_{0};

    std::vector<JointTransform> pose_prev_;
    std::vector<JointTransform> pose_target_;
    bool pose_initialised_{false};
};

// Region table for the V0.5 procedural humanoid fixture
// (build_humanoid_anatomy), derived from its joint list.
struct HumanoidRegionTable {
    std::vector<std::string> region_names;
    std::vector<std::uint16_t> joint_region;
};
[[nodiscard]] HumanoidRegionTable humanoid_anatomy_regions(const AnatomyDesc& desc);

// Interpolates two rest->current joint transforms (rotation slerp +
// translation lerp of the rigid part; scale/shear are blended linearly).
[[nodiscard]] JointTransform interpolate_joint_transform(const JointTransform& a, const JointTransform& b, double t);

} // namespace sarx
