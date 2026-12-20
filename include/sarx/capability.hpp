#pragma once

// Continuous mechanical capability model (SARX-3).
//
// Everything here is DERIVED from the authoritative AnatomicalRuntime state
// (voxel liveness, bond liveness and hit points, rig attachment, islands).
// There are no injury flags to set: the only way to change a capability is to
// damage the body.
//
// Reduced-order model, per actuator (one per DOF direction):
//
//   capacity = min(f_loadpath, f_origin, f_insertion) * f_joint        [0, 1]
//   tau_available = tau_nominal * capacity                              [N*m]
//
//   f_loadpath   bottleneck of the muscle/tendon cross-section along the
//                actuator path: over every slice boundary, the HP-weighted
//                live bonds between voxels that are still connected to BOTH
//                ends of the actuator, divided by the rest count; minimum
//                over boundaries. Severing the path gives 0 even if most of
//                the muscle volume remains.
//   f_origin /   HP-weighted live fraction of the bonds anchoring the
//   f_insertion  actuator tissue to the proximal / distal bone.
//   f_joint      1 while the articulation still has a bony lever (bone
//                continuity across the joint and an attached distal bone),
//                else 0.
//
// Muscle, tendon and anchors act in series, so the weakest element bounds
// the transmitted force: a bottleneck (min), not a product, which avoids
// counting one wound twice. Every factor is a ratio of monotonically
// non-increasing quantities, so capacity never rises without an explicit
// repair operation (none exists). Values are dimensionless except the
// nominal torques, which are authored per DOF in the anatomy schema and are
// not measured human data.

#include "sarx/anatomical_runtime.hpp"
#include "sarx/json.hpp"
#include "sarx/rig_binding.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace sarx {

enum class CapabilityStatus : std::uint8_t { Viable, Degraded, Invalid, Unknown };
[[nodiscard]] const char* capability_status_name(CapabilityStatus s);

struct CapabilityThresholds {
    // capacity >= viable  -> Viable; capacity < invalid -> Invalid.
    double viable{0.90};
    double invalid{0.05};
    // Minimum rest tissue for an actuator to be modelled at all; below this
    // the actuator is Unknown (fail closed) at the current resolution.
    std::size_t min_actuator_voxels{3};
    // A leg can bear load while its support capacity is above this.
    double support_minimum{0.25};
    double effector_minimum{0.5};
};

struct ActuatorState {
    std::string name;
    int articulation{-1};
    int dof{-1};         // global DOF index
    int direction{+1};   // +1 / -1
    double nominal_torque{};
    std::size_t rest_voxels{};
    std::size_t connected_voxels{};  // still attached and on a through path
    double f_integrity{1.0};  // mean remaining bond condition (informational)
    double f_loadpath{1.0};
    double f_origin{1.0};
    double f_insertion{1.0};
    double f_joint{1.0};
    double capacity{1.0};
    double available_torque{};
    // Resolution fallbacks used for this actuator (see capability.cpp).
    bool shared_cuff{false};     // tissue shared with the antagonist
    bool soft_anchor{false};     // an anchor runs through soft tissue, not bone
    CapabilityStatus status{CapabilityStatus::Viable};
    std::string reason;
};

struct JointCapability {
    std::string name;
    int articulation{-1};
    double bone_continuity{1.0};  // live bone-bone bonds across the joint / rest
    double distal_shaft{1.0};     // bottleneck of the distal bone cross-section
    double load_capacity{1.0};    // min of the two
    bool distal_attached{true};   // distal bone still on the rig skeleton
    bool capsular{false};         // load path is the soft-tissue capsule (no bony contact at this resolution)
    // Co-contraction stiffness scale per DOF = min(agonist, antagonist).
    std::vector<double> stiffness;
    AnatomyIslandId distal_island{kNoAnatomyIsland};
    CapabilityStatus status{CapabilityStatus::Viable};
    std::string reason;
};

struct ChainCapability {
    std::string name;
    std::string type;
    double effector_fraction{1.0};  // attached fraction of the contact regions
    double support_capacity{1.0};   // min joint load capacity along the chain
    // Weakest directional actuator capacity along the chain.
    double motor_capacity{1.0};
    double reach{};  // metres: rest length root-of-chain -> effector, 0 if lost
    // Directional actuators of the chain that are Unknown at this resolution
    // (they grant zero torque and are excluded from motor_capacity).
    std::size_t unmodelled_actuators{};
    CapabilityStatus status{CapabilityStatus::Viable};
    std::string reason;
};

struct RegionCapability {
    std::string name;
    double intact_fraction{1.0};    // alive / rest material
    double attached_fraction{1.0};  // still connected to the rig root
    double bond_condition{1.0};
    CapabilityStatus status{CapabilityStatus::Viable};
};

struct ActionAssessment {
    std::string action;
    CapabilityStatus status{CapabilityStatus::Viable};
    double bound{1.0};  // continuous bound in [0,1] (meaning per action)
    std::string reason;
};

struct CapabilitySnapshot {
    std::uint64_t tick{};
    std::uint64_t anatomy_revision{};
    // False until evaluate() has filled every region/actuator/joint/chain.
    bool complete{false};
    bool rig_released{false};
    double attached_mass{};
    Vec3 center_of_mass{};
    std::vector<RegionCapability> regions;
    std::vector<ActuatorState> actuators;  // index = dof * 2 + (direction < 0)
    std::vector<JointCapability> joints;
    std::vector<ChainCapability> chains;
    std::vector<ActionAssessment> actions;

    [[nodiscard]] const ActuatorState* find_actuator(const std::string& name) const;
    [[nodiscard]] const ActionAssessment* find_action(const std::string& name) const;
    [[nodiscard]] const ChainCapability* find_chain(const std::string& name) const;
    // Available torque of a DOF in the given direction; 0 for unknown ids.
    [[nodiscard]] double torque_limit(int dof, int direction) const;
    [[nodiscard]] Json to_json() const;
};

class CapabilityModel {
public:
    CapabilityModel() = default;
    // Precomputes rest actuator/joint geometry from the bound anatomy and the
    // undamaged runtime body.
    CapabilityModel(const BoundAnatomy& bound, const AnatomicalRuntime& rest_runtime,
                    CapabilityThresholds thresholds = {});

    // `prospective` (SARX-4R6): capability the anatomy would have if the rig
    // were re-acquired -- the blanket "released = passive" rule is skipped,
    // every anatomical rule (attachment to the main island, levers, tissue,
    // fail-closed Unknown) still applies.
    [[nodiscard]] CapabilitySnapshot evaluate(const AnatomicalRuntime& runtime, bool prospective = false) const;

    [[nodiscard]] std::size_t dof_count() const { return dofs_.size(); }
    struct DofRef {
        int articulation{-1};
        int local{-1};  // index within the articulation
        std::string name;
    };
    [[nodiscard]] const std::vector<DofRef>& dofs() const { return dofs_; }
    [[nodiscard]] int find_dof(const std::string& name) const;
    [[nodiscard]] const CapabilityThresholds& thresholds() const { return thresholds_; }
    // Rest voxel ids of an actuator's tissue (for inspection and rendering).
    [[nodiscard]] const std::vector<std::uint32_t>& actuator_voxels(std::size_t actuator) const { return actuators_[actuator].voxels; }
    [[nodiscard]] std::size_t actuator_count() const { return actuators_.size(); }
    [[nodiscard]] int find_actuator(const std::string& name) const;
    // Slice boundaries of an actuator's load path and the rest bonds that
    // carry load across one of them (inspection / exact-fraction tests).
    [[nodiscard]] std::size_t actuator_boundaries(std::size_t actuator) const { return actuators_[actuator].rest_cross.size(); }
    [[nodiscard]] std::vector<std::uint32_t> actuator_boundary_bonds(std::size_t actuator, std::size_t boundary) const;

private:
    struct ActuatorGeometry {
        std::string name;
        int articulation{-1};
        int dof{-1};
        int direction{+1};
        double nominal_torque{};
        std::vector<std::uint32_t> voxels;
        std::vector<std::int32_t> slice;         // per voxel (index-aligned)
        std::vector<std::uint32_t> start, end;   // local indices of end caps
        struct Cross { std::uint32_t bond; std::uint32_t a, b; std::int32_t boundary; bool through{false}; };
        std::vector<Cross> crossings;            // local voxel indices a, b
        std::vector<std::uint32_t> rest_cross;   // per boundary
        std::vector<std::uint32_t> internal_bonds;
        std::vector<std::uint32_t> origin_bonds, insertion_bonds;
        std::vector<std::vector<std::pair<std::uint32_t, std::uint32_t>>> adjacency;  // local -> (local, bond)
        bool modelled{false};
        bool shared_cuff{false}, soft_origin{false}, soft_insertion{false};
        std::string unmodelled_reason;
    };
    struct JointGeometry {
        std::string name;
        std::vector<std::uint32_t> across_bonds;  // bone-bone bonds across the joint (or capsule bonds)
        bool capsular{false};                     // no bony contact at this resolution: soft-tissue capsule
        std::vector<std::uint32_t> distal_bone;   // distal bone voxels near the pivot
        struct Cross { std::uint32_t bond; std::int32_t boundary; };
        std::vector<Cross> shaft_cross;
        std::vector<std::uint32_t> shaft_rest;
    };
    struct ChainGeometry {
        std::string name, type;
        std::vector<int> articulations;
        std::vector<std::uint16_t> contact_regions;
        double reach{};
        std::size_t rest_attached{};
    };

    CapabilityThresholds thresholds_{};
    std::vector<DofRef> dofs_;
    std::vector<ActuatorGeometry> actuators_;
    std::vector<JointGeometry> joints_;
    std::vector<ChainGeometry> chains_;
    std::vector<std::vector<int>> articulation_dofs_;
    std::vector<std::size_t> rest_region_attached_;
};

} // namespace sarx
