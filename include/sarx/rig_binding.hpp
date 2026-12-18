#pragma once

// Rig-to-layered-volume anatomical binding (SARX-2).
//
// Input: a RigAsset (imported skinned character) and an AnatomySchema (a
// versioned, data-driven anatomy template loaded from JSON). Output: a
// BoundAnatomy holding the AnatomyDesc consumed by sarx::AnatomyBody plus the
// per-voxel region map, the resolved articulations/actuator geometry and an
// auditable BindingReport.
//
// What is derived and what is authored:
//  - occupancy, skin weights, depth-from-surface, local limb thickness and
//    mass are DERIVED from the rest mesh and skeleton;
//  - which joints form which region, tissue thicknesses, bone fractions,
//    organ volumes, joint axes/limits and nominal actuator torques are
//    AUTHORED in the schema. A mesh and skeleton do not determine internal
//    anatomy; SARX does not claim to infer it.

#include "sarx/anatomy.hpp"
#include "sarx/json.hpp"
#include "sarx/rig_asset.hpp"

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace sarx {

class SchemaError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

inline constexpr int kAnatomySchemaVersion = 1;
inline constexpr std::uint16_t kNoRegion = 0xFFFFu;

struct SchemaRegion {
    std::string name;
    std::vector<std::string> joints;
    // Bone radius as a fraction of the local limb thickness (distance from
    // the bone axis to the surface). 0 disables bone in this region.
    double bone_fraction{0.38};
    // Whether the one-voxel bone axis may occupy surface voxels (keeps the
    // skeleton connected through thin parts; disable for fingers).
    bool surface_bone{true};
};

struct SchemaOrgan {
    Tissue tissue{Tissue::Gut};
    std::string joint;
    Vec3 center{};  // metres, rest-world axes, relative to the joint
    Vec3 radii{0.05, 0.05, 0.05};
};

// Ellipsoidal bone shell (skull, rib cage) anchored to a joint.
struct SchemaBoneShell {
    std::string joint;
    Vec3 center{};
    Vec3 radii{0.1, 0.1, 0.1};
    double thickness{0.02};
};

struct SchemaDof {
    std::string name;
    Vec3 axis{1, 0, 0};       // rest-world rotation axis through the joint
    double min_angle{-1.0};   // radians
    double max_angle{1.0};
    double torque_positive{60.0};  // nominal N*m of the +direction actuator
    double torque_negative{60.0};
    // Optional explicit muscle side for the + actuator (rest-world). When
    // zero it is derived as axis x bone direction.
    Vec3 side_positive{};
};

struct SchemaArticulation {
    std::string name;
    std::string joint;  // the rotating (child) rig joint
    std::vector<SchemaDof> dofs;
};

struct SchemaChain {
    std::string name;
    std::string type;  // "leg" or "arm"
    std::string side;  // "left" / "right" (labels only; never matched on)
    std::vector<std::string> articulations;  // proximal -> distal
    std::string effector_joint;
    std::vector<std::string> contact_regions;
};

struct AnatomySchema {
    int version{kAnatomySchemaVersion};
    std::string name;

    // Rig source.
    bool procedural_rig{false};
    std::string character_file;
    std::vector<std::string> animation_files;
    double unit_scale{1.0};
    double procedural_height{1.52};

    Vec3 forward{0, 0, 1};
    std::string root_joint;
    double voxel_size{0.03};
    bool allow_open_mesh{false};

    double skin_thickness{0.008};
    double fat_thickness{0.012};
    double marrow_fraction{0.45};
    double tendon_half_length{0.04};

    std::vector<SchemaRegion> regions;
    std::vector<SchemaOrgan> organs;
    std::vector<SchemaBoneShell> bone_shells;
    std::vector<SchemaArticulation> articulations;
    std::vector<SchemaChain> chains;

    // Idle posture as DOF angles (radians); rest pose where unlisted.
    std::vector<std::pair<std::string, double>> neutral_pose;

    // Reference clips by role ("walk", "idle", "upper", ...).
    std::vector<std::pair<std::string, std::string>> clips;
    [[nodiscard]] std::string clip_for(const std::string& role) const;
};

// Parses and validates a schema document. `base_dir` resolves relative asset
// paths. Throws SchemaError naming the offending key.
[[nodiscard]] AnatomySchema parse_anatomy_schema(const Json& doc, const std::string& base_dir = "");
[[nodiscard]] AnatomySchema load_anatomy_schema(const std::string& path);
// Loads (or generates) the rig the schema names.
[[nodiscard]] RigAsset load_schema_rig(const AnatomySchema& schema);

// ---- binding results --------------------------------------------------------

struct BoundDof {
    std::string name;
    Vec3 axis{};
    double min_angle{};
    double max_angle{};
    double torque_positive{};
    double torque_negative{};
    Vec3 side_positive{};  // unit, or zero when the muscle set is not side-split
};

// Geometry of one articulation, resolved against the rig. The actuator path
// runs along the parent segment, through the joint, a short way into the
// child segment.
struct BoundArticulation {
    std::string name;
    int joint{-1};         // rotating rig joint
    int parent_joint{-1};  // proximal anatomical joint (segment owner)
    int distal_joint{-1};  // child the bone of `joint` points at (-1 = leaf)
    Vec3 path_origin{};    // on the parent segment
    Vec3 pivot{};          // joint rest position
    Vec3 path_end{};       // into the child segment
    Vec3 distal_rest{};    // rest position of distal_joint (= pivot for a leaf)
    std::vector<BoundDof> dofs;
};

struct BoundChain {
    std::string name;
    std::string type;
    std::string side;
    std::vector<int> articulations;  // indices into BoundAnatomy::articulations
    int effector_joint{-1};
    Vec3 effector_rest{};  // rest world position of the effector joint
    std::vector<std::uint16_t> contact_regions;
};

struct MeshQuality {
    std::size_t triangles{};
    std::size_t degenerate_triangles{};
    std::size_t open_edges{};
    std::size_t nonmanifold_edges{};
    // Fraction of occupied-candidate cells on which the three axis sweeps
    // disagreed (0 for a clean closed surface).
    double axis_disagreement{};
    bool closed{false};
};

struct BindingReport {
    std::string rig_name;
    std::string rig_source;
    std::string schema_name;
    double voxel_size{};
    Vec3 bounds_min{};
    Vec3 bounds_max{};
    MeshQuality mesh;
    std::size_t voxels{};
    std::array<std::size_t, kTissueCount> voxels_by_tissue{};
    std::array<double, kTissueCount> mass_by_tissue{};
    double mass{};
    std::vector<std::pair<std::string, std::size_t>> voxels_by_region;
    std::vector<std::pair<std::string, std::string>> joint_regions;  // joint -> region
    // Skin-weight transfer audit.
    double max_weight_sum_error{};
    std::size_t voxels_without_visible_surface{};
    // Voxels whose dominant joint's bone is not reachable inside the solid by
    // a straight line (possible cross-limb aliasing).
    std::size_t alias_suspects{};
    // Occupied cells not face-connected to the main body, removed at bind.
    std::size_t dropped_fragments{};
    std::size_t dropped_fragment_voxels{};
    std::size_t thin_feature_voxels{0};   // cells added so that thin skin (fingers) is represented
    // Rest-pose consistency: max |LBS_rest(v) - rest(v)| over voxels.
    double rest_pose_error{};
    // Skeleton audit.
    std::size_t bone_voxels{};
    std::size_t skeleton_components{};
    std::vector<std::string> joints_without_bone;
    // Bone-bearing joints whose bone is not connected to the root bone.
    std::vector<std::string> joints_off_skeleton;
    std::vector<std::string> warnings;
    double build_ms{};
    std::uint64_t digest{};

    [[nodiscard]] Json to_json() const;
};

struct BoundAnatomy {
    AnatomyDesc desc;
    AnatomySchema schema;
    std::vector<std::string> region_names;
    std::vector<std::uint16_t> voxel_region;  // per voxel (index-aligned with desc.voxels)
    std::vector<std::uint16_t> joint_region;  // per rig joint (kNoRegion above the root)
    std::vector<float> voxel_depth;           // metres below the surface
    std::vector<int> joint_parent;            // rig hierarchy (per rig joint, -1 = root)
    std::vector<BoundArticulation> articulations;
    std::vector<BoundChain> chains;
    BindingReport report;

    [[nodiscard]] int find_region(const std::string& name) const;
    [[nodiscard]] int find_articulation(const std::string& name) const;
    [[nodiscard]] int find_chain(const std::string& name) const;
    [[nodiscard]] bool joint_is_descendant(int joint, int ancestor) const {
        for (int j = joint < static_cast<int>(joint_parent.size()) ? joint_parent[static_cast<std::size_t>(joint)] : -1; j >= 0;
             j = joint_parent[static_cast<std::size_t>(j)])
            if (j == ancestor) return true;
        return false;
    }
};

// Deterministic for fixed inputs: identical RigAsset + schema give an
// identical AnatomyDesc and digest. Throws SchemaError/RigImportError with an
// actionable reason for unusable input (open mesh, unmapped joints, missing
// articulation joints, empty regions, disconnected skeleton, ...).
[[nodiscard]] BoundAnatomy bind_rig_anatomy(const RigAsset& rig, const AnatomySchema& schema);

} // namespace sarx
