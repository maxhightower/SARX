#pragma once

// Neutral skinned-rig representation (SARX-2).
//
// A RigAsset is what the anatomy binder consumes: a joint hierarchy with rest
// transforms, a skinned triangle mesh, and sampled animation clips. It can be
// produced by the glTF importer (any ordinary skinned .glb/.gltf) or by the
// procedural rig generator, and written back to .glb, so every fixture goes
// through the same import path. Nothing in here knows joint names.
//
// Conventions: right-handed, +Y up, metres after `unit_scale` (the glTF
// convention). Rotations are unit quaternions (sarx::Rotation).

#include "sarx/anatomy.hpp"
#include "sarx/math.hpp"

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace sarx {

class RigImportError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct RigJoint {
    std::string name;
    int parent{-1};  // index into RigAsset::joints; parents precede children
    Vec3 rest_translation{};
    Rotation rest_rotation{};
    Vec3 rest_scale{1.0, 1.0, 1.0};
    // True when the node is listed in the source skin (ancestor-only nodes are
    // kept so their authored channels still apply, but carry no weights).
    bool skinned{false};
};

enum class RigChannelPath : std::uint8_t { Translation, Rotation, Scale };

struct RigChannel {
    int joint{-1};
    RigChannelPath path{RigChannelPath::Rotation};
    bool step{false};
    std::vector<float> times;
    std::vector<float> values;  // 3 or 4 floats per key
};

struct RigClip {
    std::string name;
    double duration{0.0};
    std::vector<RigChannel> channels;
};

struct RigPose {
    std::vector<Vec3> translation;
    std::vector<Rotation> rotation;
    std::vector<Vec3> scale;
};

struct RigAsset {
    std::string name;
    std::string source;
    std::vector<RigJoint> joints;

    // Skinned mesh in rest pose, world space, metres.
    std::vector<Vec3> rest_positions;
    std::vector<std::uint32_t> indices;
    std::vector<std::array<std::uint16_t, 4>> vertex_joints;
    std::vector<std::array<float, 4>> vertex_weights;

    std::vector<RigClip> clips;
    double unit_scale{1.0};
    std::vector<std::string> warnings;

    // Derived by finalize_rig(): joint rest world transforms and inverses.
    std::vector<JointTransform> rest_world;
    std::vector<JointTransform> rest_world_inverse;

    [[nodiscard]] int find_joint(const std::string& name) const;
    // Exact match first, then case-insensitive substring. -1 when absent.
    [[nodiscard]] int find_clip(const std::string& name) const;
    [[nodiscard]] std::vector<int> children_of(int joint) const;
    [[nodiscard]] bool is_descendant(int joint, int ancestor) const;
    [[nodiscard]] Vec3 rest_joint_position(int joint) const { return rest_world[static_cast<std::size_t>(joint)].t; }
};

// ---- affine helpers ---------------------------------------------------------
[[nodiscard]] JointTransform affine_from_trs(const Vec3& t, const Rotation& r, const Vec3& s);
[[nodiscard]] JointTransform affine_inverse(const JointTransform& m);
[[nodiscard]] JointTransform affine_from_rotation(const Rotation& r, const Vec3& pivot = {});
[[nodiscard]] JointTransform affine_translation(const Vec3& t);
[[nodiscard]] Vec3 affine_rotate(const JointTransform& m, const Vec3& v);
// Nearest rotation to the 3x3 part (drops scale/shear).
[[nodiscard]] Rotation affine_rotation(const JointTransform& m);

// ---- pose evaluation --------------------------------------------------------
// Validates hierarchy order and weights, computes rest transforms. Throws
// RigImportError with an actionable message on invalid data.
void finalize_rig(RigAsset& rig);

[[nodiscard]] RigPose rig_rest_pose(const RigAsset& rig);
// Rest pose with the clip's channels applied (name-matched at import).
[[nodiscard]] RigPose sample_rig_clip(const RigAsset& rig, int clip, double time_seconds, bool loop = true);
[[nodiscard]] std::vector<JointTransform> rig_world_transforms(const RigAsset& rig, const RigPose& pose);
// Rest-world -> current-world transform per joint: root * W_cur * W_rest^-1.
[[nodiscard]] std::vector<JointTransform> rig_skinning_transforms(
    const RigAsset& rig,
    const std::vector<JointTransform>& world,
    const JointTransform& root = {});
// Linear-blend skinning of the rest mesh (the "source" skin for error tests).
[[nodiscard]] std::vector<Vec3> rig_skin_mesh(const RigAsset& rig, const std::vector<JointTransform>& skinning);

// ---- import / export --------------------------------------------------------
struct RigImportOptions {
    // Metres per asset unit.
    double unit_scale{1.0};
    // Additional files whose animations are bound to this rig by node name.
    std::vector<std::string> animation_files;
};

// Imports the first skin of a .glb/.gltf with every mesh primitive that uses
// it. Throws RigImportError naming what is unsupported or missing.
[[nodiscard]] RigAsset load_rig_gltf(const std::string& path, const RigImportOptions& options = {});

// Writes joints, mesh, skin and clips as a binary glTF 2.0 file.
void write_rig_glb(const RigAsset& rig, const std::string& path);

// ---- procedural second rig --------------------------------------------------
// A fully procedural, original skinned character with a different hierarchy,
// joint naming, rest pose (A-pose) and proportions from the Quaternius rig.
// The mesh is an iso-surface of blended capsules/ellipsoids; clips ("Walk",
// "Idle", "Wave") are generated keyframes. Used as the independent second
// fixture for S2/S4-G.
struct ProceduralRigSpec {
    double height{1.52};
    double mesh_cell{0.015};
};
[[nodiscard]] RigAsset build_procedural_rig(const ProceduralRigSpec& spec = {});

// Order-sensitive digest of joints, mesh and clip data.
[[nodiscard]] std::uint64_t rig_digest(const RigAsset& rig);

} // namespace sarx
