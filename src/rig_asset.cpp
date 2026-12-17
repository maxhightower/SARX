#include "sarx/rig_asset.hpp"

#include "sarx/json.hpp"

#include "cgltf.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <unordered_map>

namespace sarx {
namespace {

constexpr double kPi = 3.14159265358979323846;

std::string lower(std::string s) {
    for (auto& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

Rotation rotation_from_matrix(const std::array<double, 9>& m) {
    // m is column-major, orthonormal.
    const double m00 = m[0], m10 = m[1], m20 = m[2];
    const double m01 = m[3], m11 = m[4], m21 = m[5];
    const double m02 = m[6], m12 = m[7], m22 = m[8];
    const double tr = m00 + m11 + m22;
    Rotation q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return normalized(q);
}

} // namespace

// ---------------------------------------------------------------------------
// Affine helpers
// ---------------------------------------------------------------------------

JointTransform affine_from_trs(const Vec3& t, const Rotation& r_in, const Vec3& s) {
    const Rotation r = normalized(r_in);
    const Vec3 cx = rotate(r, {1, 0, 0}) * s.x;
    const Vec3 cy = rotate(r, {0, 1, 0}) * s.y;
    const Vec3 cz = rotate(r, {0, 0, 1}) * s.z;
    JointTransform out;
    out.m = {cx.x, cx.y, cx.z, cy.x, cy.y, cy.z, cz.x, cz.y, cz.z};
    out.t = t;
    return out;
}

JointTransform affine_inverse(const JointTransform& a) {
    const auto& m = a.m;
    const double det = m[0] * (m[4] * m[8] - m[7] * m[5])
        - m[3] * (m[1] * m[8] - m[7] * m[2])
        + m[6] * (m[1] * m[5] - m[4] * m[2]);
    if (std::fabs(det) < 1e-18) throw RigImportError("singular joint transform (zero scale?)");
    const double id = 1.0 / det;
    JointTransform out;
    out.m[0] = (m[4] * m[8] - m[7] * m[5]) * id;
    out.m[1] = -(m[1] * m[8] - m[7] * m[2]) * id;
    out.m[2] = (m[1] * m[5] - m[4] * m[2]) * id;
    out.m[3] = -(m[3] * m[8] - m[6] * m[5]) * id;
    out.m[4] = (m[0] * m[8] - m[6] * m[2]) * id;
    out.m[5] = -(m[0] * m[5] - m[3] * m[2]) * id;
    out.m[6] = (m[3] * m[7] - m[6] * m[4]) * id;
    out.m[7] = -(m[0] * m[7] - m[6] * m[1]) * id;
    out.m[8] = (m[0] * m[4] - m[3] * m[1]) * id;
    const Vec3 it = affine_rotate(out, a.t);
    out.t = -it;
    return out;
}

JointTransform affine_from_rotation(const Rotation& r, const Vec3& pivot) {
    JointTransform out = affine_from_trs({}, r, {1, 1, 1});
    out.t = pivot - affine_rotate(out, pivot);
    return out;
}

JointTransform affine_translation(const Vec3& t) {
    JointTransform out;
    out.t = t;
    return out;
}

Vec3 affine_rotate(const JointTransform& m, const Vec3& v) {
    return {
        m.m[0] * v.x + m.m[3] * v.y + m.m[6] * v.z,
        m.m[1] * v.x + m.m[4] * v.y + m.m[7] * v.z,
        m.m[2] * v.x + m.m[5] * v.y + m.m[8] * v.z};
}

Rotation affine_rotation(const JointTransform& a) {
    // Gram-Schmidt the columns, then convert.
    Vec3 x{a.m[0], a.m[1], a.m[2]};
    Vec3 y{a.m[3], a.m[4], a.m[5]};
    x = normalized(x);
    y = normalized(y - x * dot(x, y));
    const Vec3 z = cross(x, y);
    return rotation_from_matrix({x.x, x.y, x.z, y.x, y.y, y.z, z.x, z.y, z.z});
}

// ---------------------------------------------------------------------------
// RigAsset
// ---------------------------------------------------------------------------

int RigAsset::find_joint(const std::string& n) const {
    for (std::size_t i = 0; i < joints.size(); ++i)
        if (joints[i].name == n) return static_cast<int>(i);
    return -1;
}

int RigAsset::find_clip(const std::string& n) const {
    for (std::size_t i = 0; i < clips.size(); ++i)
        if (clips[i].name == n) return static_cast<int>(i);
    const std::string ln = lower(n);
    for (std::size_t i = 0; i < clips.size(); ++i)
        if (lower(clips[i].name).find(ln) != std::string::npos) return static_cast<int>(i);
    return -1;
}

std::vector<int> RigAsset::children_of(int joint) const {
    std::vector<int> out;
    for (std::size_t i = 0; i < joints.size(); ++i)
        if (joints[i].parent == joint) out.push_back(static_cast<int>(i));
    return out;
}

bool RigAsset::is_descendant(int joint, int ancestor) const {
    for (int j = joint; j >= 0; j = joints[static_cast<std::size_t>(j)].parent)
        if (j == ancestor) return true;
    return false;
}

void finalize_rig(RigAsset& rig) {
    if (rig.joints.empty()) throw RigImportError(rig.source + ": rig has no joints");
    if (rig.joints.size() >= kNoJoint) throw RigImportError(rig.source + ": too many joints");
    for (std::size_t i = 0; i < rig.joints.size(); ++i) {
        const int p = rig.joints[i].parent;
        if (p >= static_cast<int>(i))
            throw RigImportError(rig.source + ": joint '" + rig.joints[i].name + "' precedes its parent");
        for (std::size_t k = 0; k < i; ++k)
            if (rig.joints[k].name == rig.joints[i].name)
                throw RigImportError(rig.source + ": duplicate joint name '" + rig.joints[i].name + "'");
    }
    if (rig.vertex_joints.size() != rig.rest_positions.size()
        || rig.vertex_weights.size() != rig.rest_positions.size())
        throw RigImportError(rig.source + ": vertex joint/weight arrays do not match positions");
    if (rig.indices.size() % 3 != 0) throw RigImportError(rig.source + ": index count is not a multiple of 3");
    for (const auto idx : rig.indices)
        if (idx >= rig.rest_positions.size()) throw RigImportError(rig.source + ": triangle index out of range");

    std::size_t renormalized = 0;
    for (std::size_t v = 0; v < rig.vertex_weights.size(); ++v) {
        float sum = 0.0f;
        for (int k = 0; k < 4; ++k) {
            auto& w = rig.vertex_weights[v][k];
            if (!(w > 0.0f) || !std::isfinite(w)) w = 0.0f;
            if (w > 0.0f && rig.vertex_joints[v][k] >= rig.joints.size())
                throw RigImportError(rig.source + ": vertex references joint index out of range");
            sum += w;
        }
        if (sum <= 1e-6f)
            throw RigImportError(rig.source + ": vertex " + std::to_string(v) + " has no skin weights");
        if (std::fabs(sum - 1.0f) > 1e-3f) ++renormalized;
        for (auto& w : rig.vertex_weights[v]) w /= sum;
    }
    if (renormalized > 0)
        rig.warnings.push_back(std::to_string(renormalized) + " vertices had non-normalised skin weights (renormalised)");

    const RigPose rest = rig_rest_pose(rig);
    rig.rest_world = rig_world_transforms(rig, rest);
    rig.rest_world_inverse.resize(rig.rest_world.size());
    for (std::size_t i = 0; i < rig.rest_world.size(); ++i)
        rig.rest_world_inverse[i] = affine_inverse(rig.rest_world[i]);
}

RigPose rig_rest_pose(const RigAsset& rig) {
    RigPose p;
    p.translation.reserve(rig.joints.size());
    p.rotation.reserve(rig.joints.size());
    p.scale.reserve(rig.joints.size());
    for (const auto& j : rig.joints) {
        p.translation.push_back(j.rest_translation);
        p.rotation.push_back(j.rest_rotation);
        p.scale.push_back(j.rest_scale);
    }
    return p;
}

RigPose sample_rig_clip(const RigAsset& rig, int clip_index, double time, bool loop) {
    RigPose pose = rig_rest_pose(rig);
    if (clip_index < 0 || clip_index >= static_cast<int>(rig.clips.size())) return pose;
    const RigClip& clip = rig.clips[static_cast<std::size_t>(clip_index)];
    double t = time;
    if (clip.duration > 1e-9) {
        if (loop) {
            t = std::fmod(t, clip.duration);
            if (t < 0.0) t += clip.duration;
        } else {
            t = std::clamp(t, 0.0, clip.duration);
        }
    } else {
        t = 0.0;
    }
    for (const RigChannel& ch : clip.channels) {
        if (ch.joint < 0 || ch.times.empty()) continue;
        const std::size_t comps = ch.path == RigChannelPath::Rotation ? 4 : 3;
        const std::size_t n = ch.times.size();
        std::size_t k1 = static_cast<std::size_t>(
            std::upper_bound(ch.times.begin(), ch.times.end(), static_cast<float>(t)) - ch.times.begin());
        std::size_t k0 = k1 == 0 ? 0 : k1 - 1;
        if (k1 >= n) k1 = n - 1;
        double a = 0.0;
        if (k1 != k0 && !ch.step) {
            const double span = static_cast<double>(ch.times[k1]) - ch.times[k0];
            a = span > 1e-12 ? std::clamp((t - ch.times[k0]) / span, 0.0, 1.0) : 0.0;
        }
        const float* v0 = &ch.values[k0 * comps];
        const float* v1 = &ch.values[k1 * comps];
        const auto j = static_cast<std::size_t>(ch.joint);
        if (ch.path == RigChannelPath::Rotation) {
            const Rotation q0{v0[3], v0[0], v0[1], v0[2]};
            const Rotation q1{v1[3], v1[0], v1[1], v1[2]};
            pose.rotation[j] = normalized(slerp(normalized(q0), normalized(q1), a));
        } else {
            const Vec3 x{v0[0] + (v1[0] - v0[0]) * a, v0[1] + (v1[1] - v0[1]) * a, v0[2] + (v1[2] - v0[2]) * a};
            if (ch.path == RigChannelPath::Translation) pose.translation[j] = x;
            else pose.scale[j] = x;
        }
    }
    return pose;
}

std::vector<JointTransform> rig_world_transforms(const RigAsset& rig, const RigPose& pose) {
    std::vector<JointTransform> world(rig.joints.size());
    for (std::size_t i = 0; i < rig.joints.size(); ++i) {
        JointTransform local = affine_from_trs(pose.translation[i], pose.rotation[i], pose.scale[i]);
        const int p = rig.joints[i].parent;
        if (p < 0) {
            // Unit scale is applied at the hierarchy root so the whole rig is
            // in metres.
            JointTransform s;
            s.m = {rig.unit_scale, 0, 0, 0, rig.unit_scale, 0, 0, 0, rig.unit_scale};
            world[i] = compose(s, local);
        } else {
            world[i] = compose(world[static_cast<std::size_t>(p)], local);
        }
    }
    return world;
}

std::vector<JointTransform> rig_skinning_transforms(
    const RigAsset& rig,
    const std::vector<JointTransform>& world,
    const JointTransform& root) {
    std::vector<JointTransform> out(world.size());
    for (std::size_t i = 0; i < world.size(); ++i)
        out[i] = compose(root, compose(world[i], rig.rest_world_inverse[i]));
    return out;
}

std::vector<Vec3> rig_skin_mesh(const RigAsset& rig, const std::vector<JointTransform>& skinning) {
    std::vector<Vec3> out(rig.rest_positions.size());
    for (std::size_t v = 0; v < out.size(); ++v) {
        Vec3 p{};
        for (int k = 0; k < 4; ++k) {
            const float w = rig.vertex_weights[v][k];
            if (w <= 0.0f) continue;
            p += skinning[rig.vertex_joints[v][k]].apply(rig.rest_positions[v]) * static_cast<double>(w);
        }
        out[v] = p;
    }
    return out;
}

std::uint64_t rig_digest(const RigAsset& rig) {
    std::uint64_t h = fnv1a64(rig.name.data(), rig.name.size());
    for (const auto& j : rig.joints) {
        h = fnv1a64(j.name.data(), j.name.size(), h);
        h = fnv1a64(&j.parent, sizeof j.parent, h);
        const float t[3] = {static_cast<float>(j.rest_translation.x), static_cast<float>(j.rest_translation.y),
                            static_cast<float>(j.rest_translation.z)};
        h = fnv1a64(t, sizeof t, h);
    }
    for (const auto& p : rig.rest_positions) {
        const float t[3] = {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
        h = fnv1a64(t, sizeof t, h);
    }
    if (!rig.indices.empty()) h = fnv1a64(rig.indices.data(), rig.indices.size() * sizeof(std::uint32_t), h);
    for (const auto& w : rig.vertex_weights) h = fnv1a64(w.data(), sizeof w, h);
    for (const auto& j : rig.vertex_joints) h = fnv1a64(j.data(), sizeof j, h);
    for (const auto& c : rig.clips) {
        h = fnv1a64(c.name.data(), c.name.size(), h);
        for (const auto& ch : c.channels)
            if (!ch.values.empty()) h = fnv1a64(ch.values.data(), ch.values.size() * sizeof(float), h);
    }
    return h;
}

// ---------------------------------------------------------------------------
// glTF import
// ---------------------------------------------------------------------------

namespace {

struct CgltfData {
    cgltf_data* data{nullptr};
    ~CgltfData() { if (data) cgltf_free(data); }
};

void open_gltf(const std::string& path, CgltfData& out) {
    cgltf_options options{};
    cgltf_result r = cgltf_parse_file(&options, path.c_str(), &out.data);
    if (r != cgltf_result_success)
        throw RigImportError(path + ": cannot parse glTF (cgltf result " + std::to_string(static_cast<int>(r))
            + "); expected a .glb or .gltf 2.0 file");
    r = cgltf_load_buffers(&options, out.data, path.c_str());
    if (r != cgltf_result_success)
        throw RigImportError(path + ": cannot load glTF buffers (external .bin missing?)");
}

void node_local(const cgltf_node& n, Vec3& t, Rotation& r, Vec3& s) {
    t = {};
    r = {};
    s = {1, 1, 1};
    if (n.has_matrix) {
        const cgltf_float* m = n.matrix;
        Vec3 cx{m[0], m[1], m[2]}, cy{m[4], m[5], m[6]}, cz{m[8], m[9], m[10]};
        s = {length(cx), length(cy), length(cz)};
        if (s.x < 1e-12 || s.y < 1e-12 || s.z < 1e-12) return;
        cx = cx / s.x; cy = cy / s.y; cz = cz / s.z;
        if (dot(cross(cx, cy), cz) < 0.0) { s.x = -s.x; cx = -cx; }
        r = rotation_from_matrix({cx.x, cx.y, cx.z, cy.x, cy.y, cy.z, cz.x, cz.y, cz.z});
        t = {m[12], m[13], m[14]};
        return;
    }
    if (n.has_translation) t = {n.translation[0], n.translation[1], n.translation[2]};
    if (n.has_rotation) r = normalized(Rotation{n.rotation[3], n.rotation[0], n.rotation[1], n.rotation[2]});
    if (n.has_scale) s = {n.scale[0], n.scale[1], n.scale[2]};
}

void bind_animations(RigAsset& rig, const cgltf_data* data, const std::string& path) {
    std::unordered_map<std::string, int> by_name, by_lower;
    for (std::size_t i = 0; i < rig.joints.size(); ++i) {
        by_name[rig.joints[i].name] = static_cast<int>(i);
        by_lower[lower(rig.joints[i].name)] = static_cast<int>(i);
    }
    std::size_t unmatched = 0, cubic = 0;
    for (cgltf_size a = 0; a < data->animations_count; ++a) {
        const cgltf_animation& src = data->animations[a];
        RigClip clip;
        clip.name = src.name ? src.name : ("Animation_" + std::to_string(a));
        for (cgltf_size c = 0; c < src.channels_count; ++c) {
            const cgltf_animation_channel& ch = src.channels[c];
            if (!ch.target_node || !ch.target_node->name || !ch.sampler || !ch.sampler->input || !ch.sampler->output)
                continue;
            int joint = -1;
            if (const auto f = by_name.find(ch.target_node->name); f != by_name.end()) joint = f->second;
            else if (const auto g = by_lower.find(lower(ch.target_node->name)); g != by_lower.end()) joint = g->second;
            if (joint < 0) { ++unmatched; continue; }
            RigChannel out;
            out.joint = joint;
            std::size_t comps = 3;
            switch (ch.target_path) {
            case cgltf_animation_path_type_translation: out.path = RigChannelPath::Translation; break;
            case cgltf_animation_path_type_rotation: out.path = RigChannelPath::Rotation; comps = 4; break;
            case cgltf_animation_path_type_scale: out.path = RigChannelPath::Scale; break;
            default: continue;  // morph weights are not supported
            }
            out.step = ch.sampler->interpolation == cgltf_interpolation_type_step;
            const bool is_cubic = ch.sampler->interpolation == cgltf_interpolation_type_cubic_spline;
            if (is_cubic) ++cubic;
            const cgltf_size n = ch.sampler->input->count;
            const cgltf_size expect = is_cubic ? n * 3 : n;
            if (ch.sampler->output->count != expect || n == 0) continue;
            out.times.resize(n);
            out.values.resize(n * comps);
            for (cgltf_size k = 0; k < n; ++k) {
                cgltf_accessor_read_float(ch.sampler->input, k, &out.times[k], 1);
                // Cubic splines store (in-tangent, value, out-tangent); the
                // value is sampled and interpolated linearly.
                cgltf_accessor_read_float(ch.sampler->output, is_cubic ? k * 3 + 1 : k, &out.values[k * comps], comps);
            }
            clip.duration = std::max(clip.duration, static_cast<double>(out.times.back()));
            clip.channels.push_back(std::move(out));
        }
        if (!clip.channels.empty()) rig.clips.push_back(std::move(clip));
    }
    if (unmatched > 0)
        rig.warnings.push_back(path + ": " + std::to_string(unmatched) + " animation channels target nodes absent from the rig (ignored)");
    if (cubic > 0)
        rig.warnings.push_back(path + ": " + std::to_string(cubic) + " cubic-spline channels sampled with linear interpolation");
}

} // namespace

RigAsset load_rig_gltf(const std::string& path, const RigImportOptions& options) {
    if (!(options.unit_scale > 0.0) || !std::isfinite(options.unit_scale))
        throw RigImportError("unit_scale must be a positive number of metres per asset unit");
    CgltfData file;
    open_gltf(path, file);
    const cgltf_data* data = file.data;
    if (data->skins_count == 0)
        throw RigImportError(path + ": file has no skin; a skinned mesh with JOINTS_0/WEIGHTS_0 is required");

    RigAsset rig;
    rig.source = path;
    rig.name = path.substr(path.find_last_of("/\\") + 1);
    rig.unit_scale = options.unit_scale;
    const cgltf_skin& skin = data->skins[0];
    if (data->skins_count > 1)
        rig.warnings.push_back(path + ": " + std::to_string(data->skins_count) + " skins present; only the first is imported");

    // Joint set = skin joints plus all of their ancestors, parents first.
    std::vector<const cgltf_node*> order;
    std::unordered_map<const cgltf_node*, int> index_of;
    std::function<int(const cgltf_node*)> add = [&](const cgltf_node* n) -> int {
        if (const auto f = index_of.find(n); f != index_of.end()) return f->second;
        const int parent = n->parent ? add(n->parent) : -1;
        const int idx = static_cast<int>(order.size());
        order.push_back(n);
        index_of[n] = idx;
        RigJoint j;
        j.name = n->name ? n->name : ("node_" + std::to_string(cgltf_node_index(data, n)));
        j.parent = parent;
        node_local(*n, j.rest_translation, j.rest_rotation, j.rest_scale);
        rig.joints.push_back(std::move(j));
        return idx;
    };
    std::vector<int> skin_to_rig(skin.joints_count);
    for (cgltf_size i = 0; i < skin.joints_count; ++i) {
        skin_to_rig[i] = add(skin.joints[i]);
        rig.joints[static_cast<std::size_t>(skin_to_rig[i])].skinned = true;
    }

    // Inverse bind matrices (identity when absent, per the glTF spec).
    std::vector<JointTransform> inverse_bind(skin.joints_count);
    if (skin.inverse_bind_matrices) {
        if (skin.inverse_bind_matrices->count != skin.joints_count)
            throw RigImportError(path + ": inverseBindMatrices count does not match joint count");
        for (cgltf_size i = 0; i < skin.joints_count; ++i) {
            cgltf_float m[16];
            cgltf_accessor_read_float(skin.inverse_bind_matrices, i, m, 16);
            inverse_bind[i].m = {m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]};
            inverse_bind[i].t = {m[12], m[13], m[14]};
        }
    }

    // Rest joint world transforms (with unit scale) to bake the rest mesh.
    {
        RigPose rest = rig_rest_pose(rig);
        rig.rest_world = rig_world_transforms(rig, rest);
    }
    std::vector<JointTransform> bind_to_rest(skin.joints_count);
    for (cgltf_size i = 0; i < skin.joints_count; ++i)
        bind_to_rest[i] = compose(rig.rest_world[static_cast<std::size_t>(skin_to_rig[i])], inverse_bind[i]);

    std::size_t skipped_primitives = 0, morph = 0, extra_influences = 0;
    for (cgltf_size ni = 0; ni < data->nodes_count; ++ni) {
        const cgltf_node& node = data->nodes[ni];
        if (!node.mesh) continue;
        if (node.skin != &skin) {
            if (!node.skin) rig.warnings.push_back(path + ": unskinned mesh node '" + std::string(node.name ? node.name : "?") + "' ignored");
            continue;
        }
        for (cgltf_size pi = 0; pi < node.mesh->primitives_count; ++pi) {
            const cgltf_primitive& prim = node.mesh->primitives[pi];
            if (prim.type != cgltf_primitive_type_triangles) { ++skipped_primitives; continue; }
            if (prim.targets_count > 0) ++morph;
            const cgltf_accessor *pos = nullptr, *jnt = nullptr, *wgt = nullptr;
            for (cgltf_size ai = 0; ai < prim.attributes_count; ++ai) {
                const cgltf_attribute& at = prim.attributes[ai];
                if (at.type == cgltf_attribute_type_position) pos = at.data;
                else if (at.type == cgltf_attribute_type_joints && at.index == 0) jnt = at.data;
                else if (at.type == cgltf_attribute_type_weights && at.index == 0) wgt = at.data;
                else if ((at.type == cgltf_attribute_type_joints || at.type == cgltf_attribute_type_weights) && at.index > 0)
                    ++extra_influences;
            }
            if (!pos) throw RigImportError(path + ": primitive without POSITION");
            if (!jnt || !wgt)
                throw RigImportError(path + ": skinned primitive in mesh '" + std::string(node.mesh->name ? node.mesh->name : "?")
                    + "' lacks JOINTS_0/WEIGHTS_0");
            if (jnt->count != pos->count || wgt->count != pos->count)
                throw RigImportError(path + ": JOINTS_0/WEIGHTS_0 counts do not match POSITION");
            const auto base = static_cast<std::uint32_t>(rig.rest_positions.size());
            for (cgltf_size v = 0; v < pos->count; ++v) {
                cgltf_float p[3];
                cgltf_uint j[4];
                cgltf_float w[4];
                cgltf_accessor_read_float(pos, v, p, 3);
                cgltf_accessor_read_uint(jnt, v, j, 4);
                cgltf_accessor_read_float(wgt, v, w, 4);
                std::array<std::uint16_t, 4> rj{};
                std::array<float, 4> rw{};
                float sum = 0.0f;
                for (int k = 0; k < 4; ++k) {
                    if (!(w[k] > 0.0f)) continue;
                    if (j[k] >= skin.joints_count)
                        throw RigImportError(path + ": vertex joint index exceeds skin joint count");
                    sum += w[k];
                }
                if (sum <= 1e-6f)
                    throw RigImportError(path + ": vertex with zero total skin weight");
                Vec3 rest{};
                for (int k = 0; k < 4; ++k) {
                    if (!(w[k] > 0.0f)) continue;
                    rj[static_cast<std::size_t>(k)] = static_cast<std::uint16_t>(skin_to_rig[j[k]]);
                    rw[static_cast<std::size_t>(k)] = w[k] / sum;
                    rest += bind_to_rest[j[k]].apply({p[0], p[1], p[2]}) * static_cast<double>(w[k] / sum);
                }
                rig.rest_positions.push_back(rest);
                rig.vertex_joints.push_back(rj);
                rig.vertex_weights.push_back(rw);
            }
            if (prim.indices) {
                for (cgltf_size k = 0; k < prim.indices->count; ++k)
                    rig.indices.push_back(base + static_cast<std::uint32_t>(cgltf_accessor_read_index(prim.indices, k)));
            } else {
                for (cgltf_size k = 0; k < pos->count; ++k) rig.indices.push_back(base + static_cast<std::uint32_t>(k));
            }
        }
    }
    if (rig.rest_positions.empty())
        throw RigImportError(path + ": no triangle primitive uses the skin");
    if (skipped_primitives > 0)
        rig.warnings.push_back(path + ": " + std::to_string(skipped_primitives) + " non-triangle primitives skipped");
    if (morph > 0) rig.warnings.push_back(path + ": morph targets ignored");
    if (extra_influences > 0)
        rig.warnings.push_back(path + ": more than four influences per vertex (JOINTS_1/WEIGHTS_1) ignored");
    rig.indices.resize(rig.indices.size() - rig.indices.size() % 3);

    bind_animations(rig, data, path);
    for (const std::string& extra : options.animation_files) {
        CgltfData anim;
        open_gltf(extra, anim);
        if (anim.data->animations_count == 0)
            rig.warnings.push_back(extra + ": contains no animations");
        bind_animations(rig, anim.data, extra);
    }
    finalize_rig(rig);
    return rig;
}

// ---------------------------------------------------------------------------
// GLB export
// ---------------------------------------------------------------------------

void write_rig_glb(const RigAsset& rig, const std::string& path) {
    std::vector<unsigned char> bin;
    Json views = Json::array();
    Json accessors = Json::array();
    auto add_view = [&](const void* data, std::size_t bytes) {
        while (bin.size() % 4) bin.push_back(0);
        Json v = Json::object();
        v.set("buffer", 0).set("byteOffset", bin.size()).set("byteLength", bytes);
        const auto* p = static_cast<const unsigned char*>(data);
        bin.insert(bin.end(), p, p + bytes);
        views.push(std::move(v));
        return static_cast<int>(views.items().size() - 1);
    };
    auto add_accessor = [&](int view, int component, std::size_t count, const char* type) {
        Json a = Json::object();
        a.set("bufferView", view).set("componentType", component).set("count", count).set("type", type);
        accessors.push(std::move(a));
        return static_cast<int>(accessors.items().size() - 1);
    };

    // The exported file stores metres directly (unit scale is baked in).
    const double us = rig.unit_scale;
    std::vector<float> pos(rig.rest_positions.size() * 3);
    Vec3 lo{1e30, 1e30, 1e30}, hi{-1e30, -1e30, -1e30};
    for (std::size_t v = 0; v < rig.rest_positions.size(); ++v) {
        const Vec3& p = rig.rest_positions[v];
        pos[v * 3] = static_cast<float>(p.x);
        pos[v * 3 + 1] = static_cast<float>(p.y);
        pos[v * 3 + 2] = static_cast<float>(p.z);
        lo = {std::min(lo.x, static_cast<double>(pos[v * 3])), std::min(lo.y, static_cast<double>(pos[v * 3 + 1])),
              std::min(lo.z, static_cast<double>(pos[v * 3 + 2]))};
        hi = {std::max(hi.x, static_cast<double>(pos[v * 3])), std::max(hi.y, static_cast<double>(pos[v * 3 + 1])),
              std::max(hi.z, static_cast<double>(pos[v * 3 + 2]))};
    }
    int a_pos = 0;
    {
        const int view = add_view(pos.data(), pos.size() * 4);
        Json a = Json::object();
        a.set("bufferView", view).set("componentType", 5126).set("count", rig.rest_positions.size()).set("type", "VEC3");
        Json mn = Json::array(), mx = Json::array();
        mn.push(lo.x).push(lo.y).push(lo.z);
        mx.push(hi.x).push(hi.y).push(hi.z);
        a.set("min", mn).set("max", mx);
        accessors.push(std::move(a));
        a_pos = static_cast<int>(accessors.items().size() - 1);
    }
    std::vector<std::uint16_t> vj(rig.vertex_joints.size() * 4);
    std::vector<float> vw(rig.vertex_weights.size() * 4);
    for (std::size_t v = 0; v < rig.vertex_joints.size(); ++v)
        for (std::size_t k = 0; k < 4; ++k) {
            vj[v * 4 + k] = rig.vertex_weights[v][k] > 0.0f ? rig.vertex_joints[v][k] : 0;
            vw[v * 4 + k] = rig.vertex_weights[v][k];
        }
    const int a_jnt = add_accessor(add_view(vj.data(), vj.size() * 2), 5123, rig.vertex_joints.size(), "VEC4");
    const int a_wgt = add_accessor(add_view(vw.data(), vw.size() * 4), 5126, rig.vertex_weights.size(), "VEC4");
    const int a_idx = add_accessor(add_view(rig.indices.data(), rig.indices.size() * 4), 5125, rig.indices.size(), "SCALAR");

    // Inverse bind = inverse of rest world (mesh is stored in rest world).
    std::vector<float> ibm(rig.joints.size() * 16, 0.0f);
    for (std::size_t j = 0; j < rig.joints.size(); ++j) {
        const JointTransform& m = rig.rest_world_inverse[j];
        float* o = &ibm[j * 16];
        o[0] = static_cast<float>(m.m[0]); o[1] = static_cast<float>(m.m[1]); o[2] = static_cast<float>(m.m[2]);
        o[4] = static_cast<float>(m.m[3]); o[5] = static_cast<float>(m.m[4]); o[6] = static_cast<float>(m.m[5]);
        o[8] = static_cast<float>(m.m[6]); o[9] = static_cast<float>(m.m[7]); o[10] = static_cast<float>(m.m[8]);
        o[12] = static_cast<float>(m.t.x); o[13] = static_cast<float>(m.t.y); o[14] = static_cast<float>(m.t.z);
        o[15] = 1.0f;
    }
    const int a_ibm = add_accessor(add_view(ibm.data(), ibm.size() * 4), 5126, rig.joints.size(), "MAT4");

    Json nodes = Json::array();
    Json skin_joints = Json::array();
    Json scene_nodes = Json::array();
    for (std::size_t j = 0; j < rig.joints.size(); ++j) {
        const RigJoint& rj = rig.joints[j];
        Json n = Json::object();
        n.set("name", rj.name);
        const double s = rj.parent < 0 ? us : 1.0;
        Json t = Json::array();
        t.push(rj.rest_translation.x * s).push(rj.rest_translation.y * s).push(rj.rest_translation.z * s);
        Json r = Json::array();
        r.push(rj.rest_rotation.x).push(rj.rest_rotation.y).push(rj.rest_rotation.z).push(rj.rest_rotation.w);
        n.set("translation", t).set("rotation", r);
        Json children = Json::array();
        for (const int c : rig.children_of(static_cast<int>(j))) children.push(c);
        if (!children.items().empty()) n.set("children", children);
        nodes.push(std::move(n));
        skin_joints.push(static_cast<int>(j));
        if (rj.parent < 0) scene_nodes.push(static_cast<int>(j));
    }
    {
        Json mesh_node = Json::object();
        mesh_node.set("name", rig.name + "_mesh").set("mesh", 0).set("skin", 0);
        nodes.push(std::move(mesh_node));
        scene_nodes.push(static_cast<int>(rig.joints.size()));
    }

    Json animations = Json::array();
    for (const RigClip& clip : rig.clips) {
        Json samplers = Json::array(), channels = Json::array();
        for (const RigChannel& ch : clip.channels) {
            const int v_in = add_view(ch.times.data(), ch.times.size() * 4);
            Json a_in = Json::object();
            a_in.set("bufferView", v_in).set("componentType", 5126).set("count", ch.times.size()).set("type", "SCALAR");
            Json mn = Json::array(), mx = Json::array();
            mn.push(static_cast<double>(ch.times.front()));
            mx.push(static_cast<double>(ch.times.back()));
            a_in.set("min", mn).set("max", mx);
            accessors.push(std::move(a_in));
            const int in_idx = static_cast<int>(accessors.items().size() - 1);
            const bool rot = ch.path == RigChannelPath::Rotation;
            const int out_idx = add_accessor(add_view(ch.values.data(), ch.values.size() * 4), 5126,
                ch.times.size(), rot ? "VEC4" : "VEC3");
            Json s = Json::object();
            s.set("input", in_idx).set("output", out_idx).set("interpolation", ch.step ? "STEP" : "LINEAR");
            samplers.push(std::move(s));
            Json target = Json::object();
            target.set("node", ch.joint).set("path", rot ? "rotation"
                : (ch.path == RigChannelPath::Translation ? "translation" : "scale"));
            Json c = Json::object();
            c.set("sampler", static_cast<int>(samplers.items().size() - 1)).set("target", target);
            channels.push(std::move(c));
        }
        Json anim = Json::object();
        anim.set("name", clip.name).set("samplers", samplers).set("channels", channels);
        animations.push(std::move(anim));
    }

    Json root = Json::object();
    Json asset = Json::object();
    asset.set("version", "2.0").set("generator", "SARX write_rig_glb");
    root.set("asset", asset);
    root.set("scene", 0);
    Json scene = Json::object();
    scene.set("nodes", scene_nodes);
    root.set("scenes", Json::array().push(scene));
    root.set("nodes", nodes);
    Json attributes = Json::object();
    attributes.set("POSITION", a_pos).set("JOINTS_0", a_jnt).set("WEIGHTS_0", a_wgt);
    Json prim = Json::object();
    prim.set("attributes", attributes).set("indices", a_idx).set("mode", 4);
    Json mesh = Json::object();
    mesh.set("name", rig.name).set("primitives", Json::array().push(prim));
    root.set("meshes", Json::array().push(mesh));
    Json skin = Json::object();
    skin.set("joints", skin_joints).set("inverseBindMatrices", a_ibm);
    root.set("skins", Json::array().push(skin));
    if (!animations.items().empty()) root.set("animations", animations);
    root.set("accessors", accessors);
    root.set("bufferViews", views);
    while (bin.size() % 4) bin.push_back(0);
    Json buffer = Json::object();
    buffer.set("byteLength", bin.size());
    root.set("buffers", Json::array().push(buffer));

    std::string json = root.dump(0);
    while (json.size() % 4) json.push_back(' ');
    std::ofstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot write " + path);
    auto u32 = [&](std::uint32_t v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    u32(0x46546C67u);
    u32(2u);
    u32(static_cast<std::uint32_t>(12 + 8 + json.size() + 8 + bin.size()));
    u32(static_cast<std::uint32_t>(json.size()));
    u32(0x4E4F534Au);
    f.write(json.data(), static_cast<std::streamsize>(json.size()));
    u32(static_cast<std::uint32_t>(bin.size()));
    u32(0x004E4942u);
    f.write(reinterpret_cast<const char*>(bin.data()), static_cast<std::streamsize>(bin.size()));
}

// ---------------------------------------------------------------------------
// Procedural rig
// ---------------------------------------------------------------------------

namespace {

struct Shape {
    Vec3 a, b;
    double ra, rb;      // radius at a and b (tapered capsule)
    Vec3 squash{1, 1, 1};  // per-axis scale of the cross-section (ellipsoidal)
};

double shape_distance(const Shape& s, const Vec3& p_in) {
    // Evaluate in squashed space around the segment midpoint.
    const Vec3 mid = (s.a + s.b) * 0.5;
    auto sq = [&](const Vec3& v) {
        return Vec3{(v.x - mid.x) / s.squash.x, (v.y - mid.y) / s.squash.y, (v.z - mid.z) / s.squash.z};
    };
    const Vec3 p = sq(p_in), a = sq(s.a), b = sq(s.b);
    const Vec3 ab = b - a;
    const double len2 = dot(ab, ab);
    const double t = len2 > 1e-12 ? std::clamp(dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    return length(p - (a + ab * t)) - (s.ra + (s.rb - s.ra) * t);
}

double smooth_min(double a, double b, double k) {
    const double h = std::clamp(0.5 + 0.5 * (b - a) / k, 0.0, 1.0);
    return b + (a - b) * h - k * h * (1.0 - h);
}

} // namespace

RigAsset build_procedural_rig(const ProceduralRigSpec& spec) {
    if (!(spec.height > 0.5) || !(spec.mesh_cell > 0.004))
        throw RigImportError("procedural rig: height must exceed 0.5 m and mesh_cell 4 mm");
    RigAsset rig;
    rig.name = "sarx_procedural_brawler";
    rig.source = "procedural:build_procedural_rig";
    const double k = spec.height / 1.52;

    struct J { std::string name; std::string parent; Vec3 p; };
    const double c40 = std::cos(40.0 * kPi / 180.0), s40 = std::sin(40.0 * kPi / 180.0);
    const Vec3 arm_dir{c40, -s40, 0.0};
    const Vec3 shoulder{0.235, 1.165, 0.0};
    const Vec3 elbow = shoulder + arm_dir * 0.34;
    const Vec3 wrist = elbow + arm_dir * 0.32;
    const Vec3 tip = wrist + arm_dir * 0.13;
    std::vector<J> defs = {
        {"Hips", "", {0, 0.72, 0}},
        {"Spine", "Hips", {0, 0.86, 0}},
        {"Chest", "Spine", {0, 1.02, 0}},
        {"Neck", "Chest", {0, 1.215, 0}},
        {"Head", "Neck", {0, 1.30, 0.005}},
        {"HeadTop", "Head", {0, 1.47, 0.005}},
    };
    for (const int side : {+1, -1}) {
        const std::string sfx = side > 0 ? ".L" : ".R";
        auto mx = [&](Vec3 p) { p.x *= side; return p; };
        auto nm = [&](const std::string& base) { return base + sfx; };
        const std::string collar = nm("Collar");
        const std::string upper = nm("UpperArm");
        const std::string fore = nm("ForeArm");
        const std::string hand = nm("Hand");
        const std::string handtip = nm("HandTip");
        const std::string upleg = nm("UpLeg");
        const std::string leg = nm("Leg");
        const std::string foot = nm("Foot");
        const std::string toe = nm("Toe");
        const std::string toetip = nm("ToeTip");
        defs.push_back({collar, "Chest", mx({0.09, 1.17, 0.0})});
        defs.push_back({upper, collar, mx(shoulder)});
        defs.push_back({fore, upper, mx(elbow)});
        defs.push_back({hand, fore, mx(wrist)});
        defs.push_back({handtip, hand, mx(tip)});
        defs.push_back({upleg, "Hips", mx({0.115, 0.69, 0.0})});
        defs.push_back({leg, upleg, mx({0.12, 0.375, 0.012})});
        defs.push_back({foot, leg, mx({0.12, 0.075, -0.012})});
        defs.push_back({toe, foot, mx({0.12, 0.045, 0.11})});
        defs.push_back({toetip, toe, mx({0.12, 0.045, 0.185})});
    }
    std::vector<Vec3> world;
    for (const J& d : defs) {
        RigJoint j;
        j.name = d.name;
        j.parent = !d.parent.empty() ? rig.find_joint(d.parent) : -1;
        const Vec3 p = d.p * k;
        j.rest_translation = j.parent < 0 ? p : p - world[static_cast<std::size_t>(j.parent)];
        j.skinned = true;
        world.push_back(p);
        rig.joints.push_back(std::move(j));
    }
    auto P = [&](const std::string& n) { return world[static_cast<std::size_t>(rig.find_joint(n))]; };

    // Body shape: blended tapered capsules.
    std::vector<Shape> shapes;
    shapes.push_back({P("Hips") + Vec3{0, 0.01, 0} * k, P("Chest") + Vec3{0, 0.05, 0} * k, 0.125 * k, 0.135 * k, {1.32, 1.0, 0.92}});
    shapes.push_back({Vec3{-0.17, 1.165, 0} * k, Vec3{0.17, 1.165, 0} * k, 0.085 * k, 0.085 * k, {1, 1, 1}});
    shapes.push_back({P("Chest") + Vec3{0, 0.14, 0} * k, P("Head"), 0.055 * k, 0.055 * k, {1, 1, 1}});
    shapes.push_back({P("Head") + Vec3{0, 0.07, 0.01} * k, P("Head") + Vec3{0, 0.10, 0.01} * k, 0.10 * k, 0.10 * k, {0.95, 1.1, 1.05}});
    for (const char* sfx : {".L", ".R"}) {
        const std::string s = sfx;
        shapes.push_back({P("UpperArm" + s), P("ForeArm" + s), 0.062 * k, 0.050 * k, {1, 1, 1}});
        shapes.push_back({P("ForeArm" + s), P("Hand" + s), 0.050 * k, 0.040 * k, {1, 1, 1}});
        shapes.push_back({P("Hand" + s), P("HandTip" + s) - (P("HandTip" + s) - P("Hand" + s)) * 0.3, 0.045 * k, 0.040 * k, {1, 1, 1}});
        shapes.push_back({P("UpLeg" + s), P("Leg" + s), 0.092 * k, 0.066 * k, {1, 1, 1}});
        shapes.push_back({P("Leg" + s), P("Foot" + s), 0.066 * k, 0.048 * k, {1, 1, 1}});
        shapes.push_back({P("Foot" + s) + Vec3{0, -0.028, -0.02} * k, P("ToeTip" + s) + Vec3{0, 0.0, -0.045} * k, 0.046 * k, 0.043 * k, {1.1, 1.0, 1.0}});
    }
    const double blend = 0.028 * k;
    auto sdf = [&](const Vec3& p) {
        double d = 1e9;
        for (const Shape& s : shapes) d = smooth_min(d, shape_distance(s, p), blend);
        return d;
    };

    // Surface extraction: boundary faces of the cell occupancy, with shared
    // vertices projected onto the iso-surface (closed by construction).
    const double c = spec.mesh_cell;
    Vec3 lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
    for (const Shape& s : shapes)
        for (const Vec3& e : {s.a, s.b}) {
            const double r = std::max(s.ra, s.rb) * 1.5 + 2 * c;
            lo = {std::min(lo.x, e.x - r), std::min(lo.y, e.y - r), std::min(lo.z, e.z - r)};
            hi = {std::max(hi.x, e.x + r), std::max(hi.y, e.y + r), std::max(hi.z, e.z + r)};
        }
    const int nx = static_cast<int>(std::ceil((hi.x - lo.x) / c)), ny = static_cast<int>(std::ceil((hi.y - lo.y) / c)),
              nz = static_cast<int>(std::ceil((hi.z - lo.z) / c));
    std::vector<std::uint8_t> occ(static_cast<std::size_t>(nx) * ny * nz, 0);
    auto at = [&](int x, int y, int z) -> std::uint8_t {
        if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) return 0;
        return occ[static_cast<std::size_t>(x) + static_cast<std::size_t>(nx) * (static_cast<std::size_t>(y) + static_cast<std::size_t>(ny) * z)];
    };
    for (int z = 0; z < nz; ++z)
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x)
                if (sdf(lo + Vec3{(x + 0.5) * c, (y + 0.5) * c, (z + 0.5) * c}) < 0.0)
                    occ[static_cast<std::size_t>(x) + static_cast<std::size_t>(nx) * (static_cast<std::size_t>(y) + static_cast<std::size_t>(ny) * z)] = 1;

    std::map<std::array<int, 3>, std::uint32_t> vertex_of;
    auto vertex = [&](int x, int y, int z) {
        const std::array<int, 3> key{x, y, z};
        const auto f = vertex_of.find(key);
        if (f != vertex_of.end()) return f->second;
        const auto id = static_cast<std::uint32_t>(rig.rest_positions.size());
        rig.rest_positions.push_back(lo + Vec3{x * c, y * c, z * c});
        vertex_of.emplace(key, id);
        return id;
    };
    // Face corner offsets, counter-clockwise seen from outside.
    static const int face[6][4][3] = {
        {{0, 0, 0}, {0, 0, 1}, {0, 1, 1}, {0, 1, 0}},  // -x
        {{1, 0, 0}, {1, 1, 0}, {1, 1, 1}, {1, 0, 1}},  // +x
        {{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}},  // -y
        {{0, 1, 0}, {0, 1, 1}, {1, 1, 1}, {1, 1, 0}},  // +y
        {{0, 0, 0}, {0, 1, 0}, {1, 1, 0}, {1, 0, 0}},  // -z
        {{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}},  // +z
    };
    static const int nb[6][3] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
    for (int z = 0; z < nz; ++z)
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                if (!at(x, y, z)) continue;
                for (int f = 0; f < 6; ++f) {
                    if (at(x + nb[f][0], y + nb[f][1], z + nb[f][2])) continue;
                    std::uint32_t q[4];
                    for (int i = 0; i < 4; ++i) q[i] = vertex(x + face[f][i][0], y + face[f][i][1], z + face[f][i][2]);
                    rig.indices.insert(rig.indices.end(), {q[0], q[1], q[2], q[0], q[2], q[3]});
                }
            }
    for (Vec3& p : rig.rest_positions) {
        for (int it = 0; it < 3; ++it) {
            const double e = c * 0.25;
            const double d = sdf(p);
            Vec3 g{sdf(p + Vec3{e, 0, 0}) - sdf(p - Vec3{e, 0, 0}), sdf(p + Vec3{0, e, 0}) - sdf(p - Vec3{0, e, 0}),
                   sdf(p + Vec3{0, 0, e}) - sdf(p - Vec3{0, 0, e})};
            g = normalized(g);
            p -= g * std::clamp(d, -c, c);
        }
    }

    // Skin weights from bone-segment distances, restricted to the nearest
    // joint and its hierarchy neighbours.
    const std::size_t nj = rig.joints.size();
    std::vector<std::vector<int>> children(nj);
    for (std::size_t j = 0; j < nj; ++j)
        if (rig.joints[j].parent >= 0) children[static_cast<std::size_t>(rig.joints[j].parent)].push_back(static_cast<int>(j));
    auto joint_distance = [&](std::size_t j, const Vec3& p) {
        double best = length(p - world[j]);
        for (const int ch : children[j]) {
            const Vec3 a = world[j], b = world[static_cast<std::size_t>(ch)];
            const Vec3 ab = b - a;
            const double t = std::clamp(dot(p - a, ab) / std::max(dot(ab, ab), 1e-12), 0.0, 1.0);
            best = std::min(best, length(p - (a + ab * t)));
        }
        return best;
    };
    const double sigma = 0.045 * k;
    rig.vertex_joints.resize(rig.rest_positions.size());
    rig.vertex_weights.resize(rig.rest_positions.size());
    for (std::size_t v = 0; v < rig.rest_positions.size(); ++v) {
        const Vec3& p = rig.rest_positions[v];
        std::size_t nearest = 0;
        double dmin = 1e9;
        for (std::size_t j = 0; j < nj; ++j) {
            if (children[j].empty()) continue;  // leaf markers carry no bone
            const double d = joint_distance(j, p);
            if (d < dmin) { dmin = d; nearest = j; }
        }
        std::vector<std::pair<double, std::size_t>> cand;
        cand.push_back({1.0, nearest});
        auto consider = [&](int j) {
            if (j < 0 || children[static_cast<std::size_t>(j)].empty()) return;
            const double d = joint_distance(static_cast<std::size_t>(j), p) - dmin;
            cand.push_back({std::exp(-(d / sigma) * (d / sigma)), static_cast<std::size_t>(j)});
        };
        consider(rig.joints[nearest].parent);
        for (const int ch : children[nearest]) consider(ch);
        std::sort(cand.begin(), cand.end(), [](const auto& a, const auto& b) {
            return a.first != b.first ? a.first > b.first : a.second < b.second;
        });
        if (cand.size() > 4) cand.resize(4);
        double sum = 0.0;
        for (const auto& cw : cand) sum += cw.first;
        for (std::size_t i = 0; i < cand.size(); ++i) {
            rig.vertex_joints[v][i] = static_cast<std::uint16_t>(cand[i].second);
            rig.vertex_weights[v][i] = static_cast<float>(cand[i].first / sum);
        }
    }

    // Generated clips (local rotations about world axes; rest locals are
    // identity so local axes are world axes).
    const double fps = 30.0;
    auto add_rotation_channel = [&](RigClip& clip, const std::string& joint, const Vec3& axis,
                                    const std::function<double(double)>& angle) {
        RigChannel ch;
        ch.joint = rig.find_joint(joint);
        ch.path = RigChannelPath::Rotation;
        const int keys = static_cast<int>(std::lround(clip.duration * fps)) + 1;
        for (int i = 0; i < keys; ++i) {
            const double t = clip.duration * i / (keys - 1);
            const Rotation q = axis_angle(axis, angle(t));
            ch.times.push_back(static_cast<float>(t));
            ch.values.insert(ch.values.end(), {static_cast<float>(q.x), static_cast<float>(q.y),
                                               static_cast<float>(q.z), static_cast<float>(q.w)});
        }
        clip.channels.push_back(std::move(ch));
    };
    const Vec3 X{1, 0, 0}, Y{0, 1, 0}, Z{0, 0, 1};
    {
        RigClip walk;
        walk.name = "Walk";
        walk.duration = 1.0;
        auto ph = [](double t) { return 2.0 * kPi * t; };
        for (const int side : {+1, -1}) {
            const std::string s = side > 0 ? ".L" : ".R";
            const double off = side > 0 ? 0.0 : kPi;
            add_rotation_channel(walk, "UpLeg" + s, X, [=](double t) { return -0.42 * std::sin(ph(t) + off); });
            add_rotation_channel(walk, "Leg" + s, X, [=](double t) { return 0.55 * std::max(0.0, std::sin(ph(t) + off + 0.9)) + 0.05; });
            add_rotation_channel(walk, "Foot" + s, X, [=](double t) { return -0.12 * std::sin(ph(t) + off + 0.4); });
            add_rotation_channel(walk, "UpperArm" + s, X, [=](double t) { return 0.35 * std::sin(ph(t) + off); });
            add_rotation_channel(walk, "ForeArm" + s, X, [=](double t) { return -0.25 - 0.12 * std::sin(ph(t) + off); });
        }
        add_rotation_channel(walk, "Spine", Y, [=](double t) { return 0.07 * std::sin(ph(t)); });
        add_rotation_channel(walk, "Chest", Y, [=](double t) { return -0.10 * std::sin(ph(t)); });
        rig.clips.push_back(std::move(walk));
    }
    {
        RigClip idle;
        idle.name = "Idle";
        idle.duration = 3.0;
        auto ph = [](double t) { return 2.0 * kPi * t / 3.0; };
        add_rotation_channel(idle, "Spine", X, [=](double t) { return 0.025 * std::sin(ph(t)); });
        add_rotation_channel(idle, "Chest", X, [=](double t) { return 0.035 * std::sin(ph(t) + 0.5); });
        add_rotation_channel(idle, "Head", Y, [=](double t) { return 0.10 * std::sin(ph(t)); });
        for (const int side : {+1, -1}) {
            const std::string s = side > 0 ? ".L" : ".R";
            add_rotation_channel(idle, "UpperArm" + s, Z, [=](double t) { return side * (-0.30 + 0.03 * std::sin(ph(t))); });
            add_rotation_channel(idle, "ForeArm" + s, X, [=](double t) { return -0.12 + 0.03 * std::sin(ph(t) + 1.0); });
        }
        rig.clips.push_back(std::move(idle));
    }
    {
        RigClip wave;
        wave.name = "Wave";
        wave.duration = 2.4;
        auto env = [](double t) { return 0.5 - 0.5 * std::cos(2.0 * kPi * std::clamp(t / 2.4, 0.0, 1.0)); };
        // Right arm rest direction is (-cos40, -sin40, 0); a negative rotation
        // about +Z raises it.
        add_rotation_channel(wave, "UpperArm.R", Z, [=](double t) { return -1.75 * env(t); });
        add_rotation_channel(wave, "ForeArm.R", Z, [=](double t) { return env(t) * (-0.55 + 0.45 * std::sin(2.0 * kPi * t * 1.6)); });
        add_rotation_channel(wave, "Chest", Z, [=](double t) { return 0.06 * env(t); });
        add_rotation_channel(wave, "Head", Y, [=](double t) { return -0.18 * env(t); });
        add_rotation_channel(wave, "UpperArm.L", Z, [=](double) { return -0.30; });
        rig.clips.push_back(std::move(wave));
    }

    finalize_rig(rig);
    return rig;
}

} // namespace sarx
