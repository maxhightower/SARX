#include "sarx/rig_binding.hpp"

#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <numeric>
#include <unordered_map>

namespace sarx {
namespace {

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Schema parsing
// ---------------------------------------------------------------------------

Vec3 parse_vec3(const Json& v, const std::string& what) {
    const auto& a = v.items(what.c_str());
    if (a.size() != 3) throw SchemaError(what + " must be an array of 3 numbers");
    return {a[0].as_number(what.c_str()), a[1].as_number(what.c_str()), a[2].as_number(what.c_str())};
}

Tissue parse_tissue(const std::string& name, const std::string& what) {
    for (std::size_t i = 0; i < kTissueCount; ++i)
        if (name == tissue_name(static_cast<Tissue>(i))) return static_cast<Tissue>(i);
    std::string known;
    for (std::size_t i = 0; i < kTissueCount; ++i) known += std::string(i ? ", " : "") + tissue_name(static_cast<Tissue>(i));
    throw SchemaError(what + ": unknown tissue '" + name + "' (known: " + known + ")");
}

std::string join_path(const std::string& base, const std::string& rel) {
    if (rel.empty() || base.empty() || rel[0] == '/' || (rel.size() > 1 && rel[1] == ':')) return rel;
    return base + "/" + rel;
}

double positive(const Json& doc, const std::string& key, double fallback, const std::string& ctx) {
    const double v = doc.number_or(key, fallback);
    if (!(v > 0.0) || !std::isfinite(v)) throw SchemaError(ctx + "." + key + " must be a positive number");
    return v;
}

} // namespace

std::string AnatomySchema::clip_for(const std::string& role) const {
    for (const auto& kv : clips)
        if (kv.first == role) return kv.second;
    return {};
}

AnatomySchema parse_anatomy_schema(const Json& doc, const std::string& base_dir) {
    try {
        if (!doc.is_object()) throw SchemaError("anatomy schema root must be an object");
        if (doc.string_or("schema", "") != "sarx.anatomy")
            throw SchemaError("missing or wrong \"schema\" tag (expected \"sarx.anatomy\")");
        AnatomySchema s;
        s.version = static_cast<int>(doc.at("version").as_number("version"));
        if (s.version != kAnatomySchemaVersion)
            throw SchemaError("unsupported anatomy schema version " + std::to_string(s.version)
                + " (this build reads version " + std::to_string(kAnatomySchemaVersion) + ")");
        s.name = doc.at("name").as_string("name");

        const Json& rig = doc.at("rig");
        s.procedural_rig = rig.string_or("kind", "gltf") == "procedural";
        if (!s.procedural_rig && rig.string_or("kind", "gltf") != "gltf")
            throw SchemaError("rig.kind must be \"gltf\" or \"procedural\"");
        if (s.procedural_rig) {
            s.procedural_height = positive(rig, "height", 1.52, "rig");
        } else {
            s.character_file = join_path(base_dir, rig.at("character").as_string("rig.character"));
            if (const Json* a = rig.find("animations"))
                for (const Json& f : a->items("rig.animations"))
                    s.animation_files.push_back(join_path(base_dir, f.as_string("rig.animations[]")));
        }
        s.unit_scale = positive(rig, "unit_scale", 1.0, "rig");
        if (const Json* f = doc.find("forward")) s.forward = normalized(parse_vec3(*f, "forward"));
        if (length(s.forward) < 0.5) throw SchemaError("forward must be a non-zero vector");
        s.root_joint = doc.at("root_joint").as_string("root_joint");
        s.voxel_size = positive(doc, "voxel_size", 0.03, "schema");
        if (s.voxel_size < 0.008 || s.voxel_size > 0.12)
            throw SchemaError("voxel_size must be within [0.008, 0.12] metres");
        s.allow_open_mesh = doc.bool_or("allow_open_mesh", false);

        if (const Json* t = doc.find("tissue")) {
            s.skin_thickness = positive(*t, "skin_thickness", s.skin_thickness, "tissue");
            s.fat_thickness = positive(*t, "fat_thickness", s.fat_thickness, "tissue");
            s.marrow_fraction = t->number_or("marrow_fraction", s.marrow_fraction);
            s.tendon_half_length = positive(*t, "tendon_half_length", s.tendon_half_length, "tissue");
            if (s.marrow_fraction < 0.0 || s.marrow_fraction > 0.9)
                throw SchemaError("tissue.marrow_fraction must be within [0, 0.9]");
        }

        for (const Json& r : doc.at("regions").items("regions")) {
            SchemaRegion region;
            region.name = r.at("name").as_string("regions[].name");
            for (const Json& j : r.at("joints").items("regions[].joints"))
                region.joints.push_back(j.as_string("regions[].joints[]"));
            if (region.joints.empty()) throw SchemaError("region '" + region.name + "' lists no joints");
            region.bone_fraction = r.number_or("bone_fraction", region.bone_fraction);
            region.surface_bone = r.bool_or("surface_bone", true);
            if (region.bone_fraction < 0.0 || region.bone_fraction > 0.9)
                throw SchemaError("region '" + region.name + "': bone_fraction must be within [0, 0.9]");
            for (const auto& other : s.regions)
                if (other.name == region.name) throw SchemaError("duplicate region '" + region.name + "'");
            s.regions.push_back(std::move(region));
        }
        if (s.regions.empty()) throw SchemaError("schema defines no regions");

        if (const Json* organs = doc.find("organs"))
            for (const Json& o : organs->items("organs")) {
                SchemaOrgan organ;
                organ.tissue = parse_tissue(o.at("tissue").as_string("organs[].tissue"), "organs[]");
                organ.joint = o.at("joint").as_string("organs[].joint");
                organ.center = parse_vec3(o.at("center"), "organs[].center");
                organ.radii = parse_vec3(o.at("radii"), "organs[].radii");
                if (organ.radii.x <= 0 || organ.radii.y <= 0 || organ.radii.z <= 0)
                    throw SchemaError("organs[].radii must be positive");
                s.organs.push_back(organ);
            }
        if (const Json* shells = doc.find("bone_shells"))
            for (const Json& o : shells->items("bone_shells")) {
                SchemaBoneShell shell;
                shell.joint = o.at("joint").as_string("bone_shells[].joint");
                shell.center = parse_vec3(o.at("center"), "bone_shells[].center");
                shell.radii = parse_vec3(o.at("radii"), "bone_shells[].radii");
                shell.thickness = positive(o, "thickness", 0.02, "bone_shells[]");
                s.bone_shells.push_back(shell);
            }

        if (const Json* arts = doc.find("articulations"))
            for (const Json& a : arts->items("articulations")) {
                SchemaArticulation art;
                art.name = a.at("name").as_string("articulations[].name");
                art.joint = a.at("joint").as_string("articulations[].joint");
                for (const Json& d : a.at("dofs").items("articulations[].dofs")) {
                    SchemaDof dof;
                    dof.name = d.at("name").as_string("dofs[].name");
                    dof.axis = parse_vec3(d.at("axis"), "dof '" + dof.name + "' axis");
                    if (length(dof.axis) < 1e-6) throw SchemaError("dof '" + dof.name + "': axis must be non-zero");
                    dof.axis = normalized(dof.axis);
                    const auto& lim = d.at("limits_deg").items("dofs[].limits_deg");
                    if (lim.size() != 2) throw SchemaError("dof '" + dof.name + "': limits_deg must be [min, max]");
                    dof.min_angle = lim[0].as_number("limits_deg") * kPi / 180.0;
                    dof.max_angle = lim[1].as_number("limits_deg") * kPi / 180.0;
                    if (!(dof.min_angle <= 0.0 && dof.max_angle >= 0.0 && dof.max_angle > dof.min_angle))
                        throw SchemaError("dof '" + dof.name + "': limits must satisfy min <= 0 <= max (rest pose is angle 0)");
                    const auto& tq = d.at("torque").items("dofs[].torque");
                    if (tq.size() != 2) throw SchemaError("dof '" + dof.name + "': torque must be [positive, negative] N*m");
                    dof.torque_positive = tq[0].as_number("torque");
                    dof.torque_negative = tq[1].as_number("torque");
                    if (!(dof.torque_positive > 0.0) || !(dof.torque_negative > 0.0))
                        throw SchemaError("dof '" + dof.name + "': nominal torques must be positive");
                    if (const Json* side = d.find("side_positive")) dof.side_positive = normalized(parse_vec3(*side, "side_positive"));
                    art.dofs.push_back(dof);
                }
                if (art.dofs.empty() || art.dofs.size() > 3)
                    throw SchemaError("articulation '" + art.name + "' must define 1 to 3 dofs");
                for (std::size_t i = 0; i < art.dofs.size(); ++i)
                    for (std::size_t k = i + 1; k < art.dofs.size(); ++k)
                        if (std::fabs(dot(art.dofs[i].axis, art.dofs[k].axis)) > 1e-3)
                            throw SchemaError("articulation '" + art.name + "': dof axes must be mutually orthogonal");
                for (const auto& other : s.articulations) {
                    if (other.name == art.name) throw SchemaError("duplicate articulation '" + art.name + "'");
                    if (other.joint == art.joint)
                        throw SchemaError("joint '" + art.joint + "' is driven by two articulations");
                }
                s.articulations.push_back(std::move(art));
            }

        if (const Json* chains = doc.find("chains"))
            for (const Json& c : chains->items("chains")) {
                SchemaChain chain;
                chain.name = c.at("name").as_string("chains[].name");
                chain.type = c.at("type").as_string("chains[].type");
                if (chain.type != "leg" && chain.type != "arm")
                    throw SchemaError("chain '" + chain.name + "': type must be \"leg\" or \"arm\"");
                chain.side = c.string_or("side", "");
                for (const Json& a : c.at("articulations").items("chains[].articulations"))
                    chain.articulations.push_back(a.as_string("chains[].articulations[]"));
                chain.effector_joint = c.at("effector_joint").as_string("chains[].effector_joint");
                for (const Json& r : c.at("contact_regions").items("chains[].contact_regions"))
                    chain.contact_regions.push_back(r.as_string("chains[].contact_regions[]"));
                if (chain.articulations.empty()) throw SchemaError("chain '" + chain.name + "' lists no articulations");
                if (chain.contact_regions.empty()) throw SchemaError("chain '" + chain.name + "' lists no contact_regions");
                s.chains.push_back(std::move(chain));
            }

        if (const Json* np = doc.find("neutral_pose_deg"))
            for (const auto& kv : np->members("neutral_pose_deg")) {
                bool known = false;
                for (const auto& a : s.articulations)
                    for (const auto& d : a.dofs) known = known || d.name == kv.first;
                if (!known) throw SchemaError("neutral_pose_deg names unknown dof '" + kv.first + "'");
                s.neutral_pose.emplace_back(kv.first, kv.second.as_number("neutral_pose_deg value") * 3.14159265358979323846 / 180.0);
            }
        if (const Json* clips = doc.find("clips"))
            for (const auto& kv : clips->members("clips"))
                s.clips.emplace_back(kv.first, kv.second.as_string("clips value"));
        return s;
    } catch (const JsonError& e) {
        throw SchemaError(std::string("anatomy schema: ") + e.what());
    }
}

AnatomySchema load_anatomy_schema(const std::string& path) {
    Json doc;
    try {
        doc = Json::parse_file(path);
    } catch (const JsonError& e) {
        throw SchemaError(e.what());
    }
    std::string base;
    const auto slash = path.find_last_of("/\\");
    if (slash != std::string::npos) base = path.substr(0, slash);
    // Asset paths are written relative to the repository root when the
    // schema sits in <root>/assets/anatomy/.
    const std::string root_hint = doc.string_or("asset_root", "");
    if (!root_hint.empty()) base = join_path(base, root_hint);
    try {
        return parse_anatomy_schema(doc, base);
    } catch (const SchemaError& e) {
        throw SchemaError(path + ": " + e.what());
    }
}

RigAsset load_schema_rig(const AnatomySchema& schema) {
    if (schema.procedural_rig) {
        ProceduralRigSpec spec;
        spec.height = schema.procedural_height;
        RigAsset rig = build_procedural_rig(spec);
        return rig;
    }
    RigImportOptions options;
    options.unit_scale = schema.unit_scale;
    options.animation_files = schema.animation_files;
    return load_rig_gltf(schema.character_file, options);
}

// ---------------------------------------------------------------------------
// Binding
// ---------------------------------------------------------------------------

namespace {

struct Tri {
    Vec3 a, b, c;
    std::uint32_t ia, ib, ic;
};

Vec3 closest_on_triangle(const Vec3& p, const Tri& t, double& u, double& v, double& w) {
    // Ericson, Real-Time Collision Detection 5.1.5.
    const Vec3 ab = t.b - t.a, ac = t.c - t.a, ap = p - t.a;
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) { u = 1; v = 0; w = 0; return t.a; }
    const Vec3 bp = p - t.b;
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) { u = 0; v = 1; w = 0; return t.b; }
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double s = d1 / (d1 - d3);
        u = 1 - s; v = s; w = 0;
        return t.a + ab * s;
    }
    const Vec3 cp = p - t.c;
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) { u = 0; v = 0; w = 1; return t.c; }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double s = d2 / (d2 - d6);
        u = 1 - s; v = 0; w = s;
        return t.a + ac * s;
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double s = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        u = 0; v = 1 - s; w = s;
        return t.b + (t.c - t.b) * s;
    }
    const double denom = 1.0 / (va + vb + vc);
    v = vb * denom;
    w = vc * denom;
    u = 1.0 - v - w;
    return t.a + ab * v + ac * w;
}

double solid_angle(const Vec3& p, const Tri& t) {
    const Vec3 a = t.a - p, b = t.b - p, c = t.c - p;
    const double la = length(a), lb = length(b), lc = length(c);
    const double num = dot(a, cross(b, c));
    const double den = la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb;
    return 2.0 * std::atan2(num, den);
}

Vec3 closest_on_segment(const Vec3& p, const Vec3& a, const Vec3& b, double* t_out = nullptr) {
    const Vec3 ab = b - a;
    const double len2 = dot(ab, ab);
    const double t = len2 > 1e-14 ? std::clamp(dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    if (t_out) *t_out = t;
    return a + ab * t;
}

struct Grid {
    double h{};
    std::array<int, 3> lo{}, dim{};
    std::vector<std::int32_t> cell;  // voxel index or -1

    [[nodiscard]] std::array<int, 3> cell_of(const Vec3& p) const {
        return {static_cast<int>(std::floor(p.x / h)), static_cast<int>(std::floor(p.y / h)),
                static_cast<int>(std::floor(p.z / h))};
    }
    [[nodiscard]] std::int32_t at(int x, int y, int z) const {
        x -= lo[0]; y -= lo[1]; z -= lo[2];
        if (x < 0 || y < 0 || z < 0 || x >= dim[0] || y >= dim[1] || z >= dim[2]) return -1;
        return cell[static_cast<std::size_t>(x) + static_cast<std::size_t>(dim[0])
            * (static_cast<std::size_t>(y) + static_cast<std::size_t>(dim[1]) * static_cast<std::size_t>(z))];
    }
    [[nodiscard]] std::int32_t at(const std::array<int, 3>& c) const { return at(c[0], c[1], c[2]); }
    [[nodiscard]] std::int32_t at_point(const Vec3& p) const { return at(cell_of(p)); }
    [[nodiscard]] Vec3 center(const std::array<int, 3>& c) const {
        return {(c[0] + 0.5) * h, (c[1] + 0.5) * h, (c[2] + 0.5) * h};
    }
    // True when the straight segment a->b stays inside occupied cells, apart
    // from the last `skip_end` metres before b.
    [[nodiscard]] bool visible(const Vec3& a, const Vec3& b, double skip_end) const {
        const double len = length(b - a);
        const double usable = len - skip_end;
        if (usable <= 0.0) return true;
        const int steps = std::max(1, static_cast<int>(std::ceil(usable / (0.5 * h))));
        for (int i = 1; i <= steps; ++i) {
            const Vec3 p = a + (b - a) * (usable * i / steps / len);
            if (at_point(p) < 0) return false;
        }
        return true;
    }
};

// Uniform triangle grid for nearest-surface queries.
struct TriGrid {
    double g{};
    Vec3 lo{};
    std::array<int, 3> dim{};
    std::vector<std::vector<std::uint32_t>> bins;

    void build(const std::vector<Tri>& tris, const Vec3& bmin, const Vec3& bmax, double cell) {
        g = cell;
        lo = bmin - Vec3{g, g, g};
        dim = {static_cast<int>(std::ceil((bmax.x - lo.x) / g)) + 2, static_cast<int>(std::ceil((bmax.y - lo.y) / g)) + 2,
               static_cast<int>(std::ceil((bmax.z - lo.z) / g)) + 2};
        bins.assign(static_cast<std::size_t>(dim[0]) * dim[1] * dim[2], {});
        for (std::uint32_t i = 0; i < tris.size(); ++i) {
            const Tri& t = tris[i];
            const Vec3 mn{std::min({t.a.x, t.b.x, t.c.x}), std::min({t.a.y, t.b.y, t.c.y}), std::min({t.a.z, t.b.z, t.c.z})};
            const Vec3 mx{std::max({t.a.x, t.b.x, t.c.x}), std::max({t.a.y, t.b.y, t.c.y}), std::max({t.a.z, t.b.z, t.c.z})};
            const auto a = idx(mn), b = idx(mx);
            for (int z = a[2]; z <= b[2]; ++z)
                for (int y = a[1]; y <= b[1]; ++y)
                    for (int x = a[0]; x <= b[0]; ++x) bins[flat(x, y, z)].push_back(i);
        }
    }
    [[nodiscard]] std::array<int, 3> idx(const Vec3& p) const {
        return {std::clamp(static_cast<int>(std::floor((p.x - lo.x) / g)), 0, dim[0] - 1),
                std::clamp(static_cast<int>(std::floor((p.y - lo.y) / g)), 0, dim[1] - 1),
                std::clamp(static_cast<int>(std::floor((p.z - lo.z) / g)), 0, dim[2] - 1)};
    }
    [[nodiscard]] std::size_t flat(int x, int y, int z) const {
        return static_cast<std::size_t>(x) + static_cast<std::size_t>(dim[0])
            * (static_cast<std::size_t>(y) + static_cast<std::size_t>(dim[1]) * static_cast<std::size_t>(z));
    }

    struct Hit {
        double dist;
        std::uint32_t tri;
        Vec3 point;
        double u, v, w;
    };
    // All triangles within (nearest distance + slack), sorted by distance.
    void query(const std::vector<Tri>& tris, const Vec3& p, double slack, std::vector<Hit>& out,
               std::vector<std::uint32_t>& stamp, std::uint32_t tag) const {
        out.clear();
        const auto c = idx(p);
        double best = std::numeric_limits<double>::infinity();
        const int max_ring = std::max({dim[0], dim[1], dim[2]});
        for (int ring = 0; ring <= max_ring; ++ring) {
            // Everything closer than (ring * g) has been visited once ring
            // cells are done.
            if (best + slack < (ring - 1) * g) break;
            for (int z = c[2] - ring; z <= c[2] + ring; ++z) {
                if (z < 0 || z >= dim[2]) continue;
                for (int y = c[1] - ring; y <= c[1] + ring; ++y) {
                    if (y < 0 || y >= dim[1]) continue;
                    for (int x = c[0] - ring; x <= c[0] + ring; ++x) {
                        if (x < 0 || x >= dim[0]) continue;
                        if (std::max({std::abs(x - c[0]), std::abs(y - c[1]), std::abs(z - c[2])}) != ring) continue;
                        for (const std::uint32_t ti : bins[flat(x, y, z)]) {
                            if (stamp[ti] == tag) continue;
                            stamp[ti] = tag;
                            Hit h;
                            h.tri = ti;
                            h.point = closest_on_triangle(p, tris[ti], h.u, h.v, h.w);
                            h.dist = length(h.point - p);
                            best = std::min(best, h.dist);
                            out.push_back(h);
                        }
                    }
                }
            }
        }
        const double limit = best + slack;
        out.erase(std::remove_if(out.begin(), out.end(), [&](const Hit& h) { return h.dist > limit; }), out.end());
        std::sort(out.begin(), out.end(), [](const Hit& a, const Hit& b) {
            return a.dist != b.dist ? a.dist < b.dist : a.tri < b.tri;
        });
    }
};

} // namespace

int BoundAnatomy::find_region(const std::string& name) const {
    for (std::size_t i = 0; i < region_names.size(); ++i)
        if (region_names[i] == name) return static_cast<int>(i);
    return -1;
}
int BoundAnatomy::find_articulation(const std::string& name) const {
    for (std::size_t i = 0; i < articulations.size(); ++i)
        if (articulations[i].name == name) return static_cast<int>(i);
    return -1;
}
int BoundAnatomy::find_chain(const std::string& name) const {
    for (std::size_t i = 0; i < chains.size(); ++i)
        if (chains[i].name == name) return static_cast<int>(i);
    return -1;
}

Json BindingReport::to_json() const {
    Json j = Json::object();
    j.set("rig", rig_name).set("rig_source", rig_source).set("schema", schema_name);
    j.set("voxel_size", voxel_size);
    j.set("bounds_min", Json::array().push(bounds_min.x).push(bounds_min.y).push(bounds_min.z));
    j.set("bounds_max", Json::array().push(bounds_max.x).push(bounds_max.y).push(bounds_max.z));
    Json m = Json::object();
    m.set("triangles", mesh.triangles).set("degenerate_triangles", mesh.degenerate_triangles)
        .set("open_edges", mesh.open_edges).set("nonmanifold_edges", mesh.nonmanifold_edges)
        .set("axis_disagreement", mesh.axis_disagreement).set("closed", mesh.closed);
    j.set("mesh", m);
    j.set("voxels", voxels).set("mass_kg", mass);
    Json tissues = Json::object(), masses = Json::object();
    for (std::size_t i = 0; i < kTissueCount; ++i) {
        tissues.set(tissue_name(static_cast<Tissue>(i)), voxels_by_tissue[i]);
        masses.set(tissue_name(static_cast<Tissue>(i)), mass_by_tissue[i]);
    }
    j.set("voxels_by_tissue", tissues).set("mass_by_tissue_kg", masses);
    Json regions = Json::object();
    for (const auto& kv : voxels_by_region) regions.set(kv.first, kv.second);
    j.set("voxels_by_region", regions);
    Json joints = Json::object();
    for (const auto& kv : joint_regions) joints.set(kv.first, kv.second);
    j.set("joint_regions", joints);
    j.set("max_weight_sum_error", max_weight_sum_error);
    j.set("voxels_without_visible_surface", voxels_without_visible_surface);
    j.set("alias_suspects", alias_suspects);
    j.set("dropped_fragments", dropped_fragments).set("dropped_fragment_voxels", dropped_fragment_voxels);
    j.set("rest_pose_error", rest_pose_error);
    j.set("bone_voxels", bone_voxels).set("skeleton_components", skeleton_components);
    Json nb = Json::array();
    for (const auto& n : joints_without_bone) nb.push(n);
    j.set("joints_without_bone", nb);
    Json off = Json::array();
    for (const auto& n : joints_off_skeleton) off.push(n);
    j.set("joints_off_skeleton", off);
    Json w = Json::array();
    for (const auto& n : warnings) w.push(n);
    j.set("warnings", w);
    j.set("build_ms", build_ms).set("digest", hex64(digest));
    return j;
}

BoundAnatomy bind_rig_anatomy(const RigAsset& rig, const AnatomySchema& schema) {
    const auto t_start = std::chrono::steady_clock::now();
    BoundAnatomy out;
    out.schema = schema;
    BindingReport& rep = out.report;
    rep.rig_name = rig.name;
    rep.rig_source = rig.source;
    rep.schema_name = schema.name;
    rep.voxel_size = schema.voxel_size;
    rep.warnings = rig.warnings;
    const double h = schema.voxel_size;
    const std::size_t nj = rig.joints.size();

    // ---- joint -> region map -------------------------------------------
    const int root = rig.find_joint(schema.root_joint);
    if (root < 0) throw SchemaError("root_joint '" + schema.root_joint + "' is not a joint of rig '" + rig.name + "'");
    out.joint_region.assign(nj, kNoRegion);
    for (const auto& j : rig.joints) out.joint_parent.push_back(j.parent);
    for (std::size_t r = 0; r < schema.regions.size(); ++r) {
        out.region_names.push_back(schema.regions[r].name);
        for (const std::string& jn : schema.regions[r].joints) {
            const int j = rig.find_joint(jn);
            if (j < 0) throw SchemaError("region '" + schema.regions[r].name + "' names joint '" + jn + "' which is not in rig '" + rig.name + "'");
            if (!rig.is_descendant(j, root))
                throw SchemaError("region '" + schema.regions[r].name + "': joint '" + jn + "' is not under root_joint '" + schema.root_joint + "'");
            if (out.joint_region[static_cast<std::size_t>(j)] != kNoRegion)
                throw SchemaError("joint '" + jn + "' is assigned to two regions");
            out.joint_region[static_cast<std::size_t>(j)] = static_cast<std::uint16_t>(r);
        }
    }
    // Unlisted joints inherit the region of their nearest listed ancestor.
    for (std::size_t j = 0; j < nj; ++j) {
        if (!rig.is_descendant(static_cast<int>(j), root)) continue;
        if (out.joint_region[j] != kNoRegion) continue;
        const int p = rig.joints[j].parent;
        if (p >= 0 && out.joint_region[static_cast<std::size_t>(p)] != kNoRegion) {
            out.joint_region[j] = out.joint_region[static_cast<std::size_t>(p)];
        } else {
            throw SchemaError("joint '" + rig.joints[j].name + "' has no region and no mapped ancestor; add it to a region");
        }
    }
    for (std::size_t j = 0; j < nj; ++j)
        rep.joint_regions.emplace_back(rig.joints[j].name,
            out.joint_region[j] == kNoRegion ? std::string("<above root>") : out.region_names[out.joint_region[j]]);

    // ---- triangles and mesh quality ------------------------------------
    std::vector<Tri> tris;
    tris.reserve(rig.indices.size() / 3);
    Vec3 bmin{1e30, 1e30, 1e30}, bmax{-1e30, -1e30, -1e30};
    for (const Vec3& p : rig.rest_positions) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            throw RigImportError(rig.source + ": non-finite vertex position");
        bmin = {std::min(bmin.x, p.x), std::min(bmin.y, p.y), std::min(bmin.z, p.z)};
        bmax = {std::max(bmax.x, p.x), std::max(bmax.y, p.y), std::max(bmax.z, p.z)};
    }
    rep.bounds_min = bmin;
    rep.bounds_max = bmax;
    const double extent = std::max({bmax.x - bmin.x, bmax.y - bmin.y, bmax.z - bmin.z});
    if (extent < 0.2 || extent > 10.0)
        throw RigImportError(rig.source + ": rest mesh extent is " + std::to_string(extent)
            + " m; expected a character between 0.2 m and 10 m - check rig.unit_scale");
    {
        // Weld coincident vertices (UV seams split them) before edge audit.
        std::map<std::array<std::int64_t, 3>, std::uint32_t> weld;
        std::vector<std::uint32_t> welded(rig.rest_positions.size());
        for (std::size_t v = 0; v < rig.rest_positions.size(); ++v) {
            const Vec3& p = rig.rest_positions[v];
            const std::array<std::int64_t, 3> key{std::llround(p.x * 2e5), std::llround(p.y * 2e5), std::llround(p.z * 2e5)};
            welded[v] = weld.emplace(key, static_cast<std::uint32_t>(weld.size())).first->second;
        }
        std::map<std::pair<std::uint32_t, std::uint32_t>, int> edges;
        for (std::size_t i = 0; i + 2 < rig.indices.size(); i += 3) {
            Tri t{rig.rest_positions[rig.indices[i]], rig.rest_positions[rig.indices[i + 1]], rig.rest_positions[rig.indices[i + 2]],
                  rig.indices[i], rig.indices[i + 1], rig.indices[i + 2]};
            if (length(cross(t.b - t.a, t.c - t.a)) < 1e-12) { ++rep.mesh.degenerate_triangles; continue; }
            tris.push_back(t);
            const std::uint32_t w[3] = {welded[t.ia], welded[t.ib], welded[t.ic]};
            for (int e = 0; e < 3; ++e) {
                const auto a = w[e], b = w[(e + 1) % 3];
                if (a == b) continue;
                ++edges[{std::min(a, b), std::max(a, b)}];
            }
        }
        for (const auto& kv : edges) {
            if (kv.second == 1) ++rep.mesh.open_edges;
            else if (kv.second > 2) ++rep.mesh.nonmanifold_edges;
        }
        rep.mesh.triangles = tris.size();
        rep.mesh.closed = rep.mesh.open_edges == 0;
    }
    if (tris.empty()) throw RigImportError(rig.source + ": mesh has no non-degenerate triangles");
    if (!rep.mesh.closed && !schema.allow_open_mesh)
        throw SchemaError("rest mesh of '" + rig.name + "' is not closed (" + std::to_string(rep.mesh.open_edges)
            + " open edges). Close the mesh, or set \"allow_open_mesh\": true to accept the bounded "
              "majority-vote / winding-number fill (quality is reported as mesh.axis_disagreement)");
    if (!rep.mesh.closed)
        rep.warnings.push_back("open mesh accepted by schema: " + std::to_string(rep.mesh.open_edges)
            + " open edges; occupancy uses three-axis majority with generalized winding number on disagreement");

    // ---- occupancy -------------------------------------------------------
    Grid grid;
    grid.h = h;
    for (int k = 0; k < 3; ++k) {
        const double lo = k == 0 ? bmin.x : k == 1 ? bmin.y : bmin.z;
        const double hi = k == 0 ? bmax.x : k == 1 ? bmax.y : bmax.z;
        grid.lo[k] = static_cast<int>(std::floor(lo / h)) - 1;
        grid.dim[k] = static_cast<int>(std::floor(hi / h)) + 1 - grid.lo[k] + 1;
    }
    const std::size_t ncell = static_cast<std::size_t>(grid.dim[0]) * grid.dim[1] * grid.dim[2];
    if (ncell > 60'000'000) throw SchemaError("voxel grid too large; increase voxel_size");
    auto flat = [&](int x, int y, int z) {
        return static_cast<std::size_t>(x) + static_cast<std::size_t>(grid.dim[0])
            * (static_cast<std::size_t>(y) + static_cast<std::size_t>(grid.dim[1]) * static_cast<std::size_t>(z));
    };
    std::vector<std::uint8_t> votes(ncell, 0);
    // Deterministic sub-micron sample offset keeps cell centres off mesh
    // vertices/edges that sit exactly on grid lines.
    const Vec3 jitter{3.7e-7, 5.3e-7, 7.1e-7};
    for (int axis = 0; axis < 3; ++axis) {
        const int ua = (axis + 1) % 3, va = (axis + 2) % 3;
        auto comp = [](const Vec3& p, int k) { return k == 0 ? p.x : k == 1 ? p.y : p.z; };
        const int du = grid.dim[ua], dv = grid.dim[va];
        std::vector<std::vector<std::pair<double, int>>> columns(static_cast<std::size_t>(du) * dv);
        for (const Tri& t : tris) {
            const double au = comp(t.a, ua), av = comp(t.a, va), bu = comp(t.b, ua), bv = comp(t.b, va),
                         cu = comp(t.c, ua), cv = comp(t.c, va);
            const double area = (bu - au) * (cv - av) - (cu - au) * (bv - av);
            if (std::fabs(area) < 1e-18) continue;
            const int sign = area > 0.0 ? 1 : -1;
            const int u0 = std::max(0, static_cast<int>(std::floor(std::min({au, bu, cu}) / h)) - grid.lo[ua]);
            const int u1 = std::min(du - 1, static_cast<int>(std::floor(std::max({au, bu, cu}) / h)) - grid.lo[ua]);
            const int v0 = std::max(0, static_cast<int>(std::floor(std::min({av, bv, cv}) / h)) - grid.lo[va]);
            const int v1 = std::min(dv - 1, static_cast<int>(std::floor(std::max({av, bv, cv}) / h)) - grid.lo[va]);
            for (int v = v0; v <= v1; ++v)
                for (int u = u0; u <= u1; ++u) {
                    const double pu = (u + grid.lo[ua] + 0.5) * h + comp(jitter, ua);
                    const double pv = (v + grid.lo[va] + 0.5) * h + comp(jitter, va);
                    const double w0 = ((bu - pu) * (cv - pv) - (cu - pu) * (bv - pv)) / area;
                    const double w1 = ((cu - pu) * (av - pv) - (au - pu) * (cv - pv)) / area;
                    const double w2 = 1.0 - w0 - w1;
                    if (w0 < 0.0 || w1 < 0.0 || w2 < 0.0) continue;
                    const double depth = w0 * comp(t.a, axis) + w1 * comp(t.b, axis) + w2 * comp(t.c, axis);
                    columns[static_cast<std::size_t>(u) + static_cast<std::size_t>(du) * v].push_back({depth, sign});
                }
        }
        for (int v = 0; v < dv; ++v)
            for (int u = 0; u < du; ++u) {
                auto& col = columns[static_cast<std::size_t>(u) + static_cast<std::size_t>(du) * v];
                if (col.empty()) continue;
                std::sort(col.begin(), col.end());
                int winding = 0;
                for (const auto& c : col) winding += c.second;
                // Walk upward: winding(point) = sum of signs of crossings above.
                std::size_t next = 0;
                for (int a = 0; a < grid.dim[axis]; ++a) {
                    const double pa = (a + grid.lo[axis] + 0.5) * h + comp(jitter, axis);
                    while (next < col.size() && col[next].first <= pa) winding -= col[next++].second;
                    if (winding == 0) continue;
                    int xyz[3];
                    xyz[axis] = a; xyz[ua] = u; xyz[va] = v;
                    ++votes[flat(xyz[0], xyz[1], xyz[2])];
                }
            }
    }
    grid.cell.assign(ncell, -1);
    std::size_t any = 0, disagree = 0;
    std::vector<std::array<int, 3>> cells;
    for (int z = 0; z < grid.dim[2]; ++z)
        for (int y = 0; y < grid.dim[1]; ++y)
            for (int x = 0; x < grid.dim[0]; ++x) {
                const std::uint8_t v = votes[flat(x, y, z)];
                if (v == 0) continue;
                ++any;
                bool inside = v == 3;
                if (v != 3) {
                    ++disagree;
                    const Vec3 p = Vec3{(x + grid.lo[0] + 0.5) * h, (y + grid.lo[1] + 0.5) * h, (z + grid.lo[2] + 0.5) * h} + jitter;
                    double w = 0.0;
                    for (const Tri& t : tris) w += solid_angle(p, t);
                    inside = std::fabs(w) / (4.0 * kPi) > 0.5;
                }
                if (!inside) continue;
                grid.cell[flat(x, y, z)] = static_cast<std::int32_t>(cells.size());
                cells.push_back({x + grid.lo[0], y + grid.lo[1], z + grid.lo[2]});
            }
    rep.mesh.axis_disagreement = any > 0 ? static_cast<double>(disagree) / static_cast<double>(any) : 0.0;
    // Thin-feature completion (SARX-4R2/R3): skin that no voxel represents
    // (no centre within one voxel size: fingers and toes thinner than the
    // lattice, a whole hand at 5 cm) gets the cell that contains it. The
    // largest-component rule below still drops anything that does not join
    // the body. Deterministic in vertex order.
    static const bool cover_thin = std::getenv("SARX_BIND_NO_COVER") == nullptr;
    if (cover_thin) {
        // Grown outward from the body in rounds: a round adds every empty
        // cell that holds unrepresented skin and shares a face with a voxel.
        // The result does not depend on vertex order and is face-connected.
        // Only in regions that are genuinely thinner than the lattice: at
        // least a quarter of the region's skin is unrepresented (Quaternius
        // hands at 2.5 cm: 67%; its feet: 11%, scattered surface misses
        // whose grown single voxels flapped at rest, SARX-4R2).
        auto vertex_region = [&](std::size_t i) {
            int top = 0;
            for (int k = 1; k < 4; ++k)
                if (rig.vertex_weights[i][static_cast<std::size_t>(k)] > rig.vertex_weights[i][static_cast<std::size_t>(top)]) top = k;
            const std::uint16_t r = out.joint_region[rig.vertex_joints[i][static_cast<std::size_t>(top)]];
            return r == kNoRegion ? out.joint_region[static_cast<std::size_t>(root)] : r;
        };
        auto represented = [&](const Vec3& p) {
            const auto c0 = grid.cell_of(p);
            for (int dz = -1; dz <= 1; ++dz)
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx) {
                        const std::array<int, 3> cc{c0[0] + dx, c0[1] + dy, c0[2] + dz};
                        if (grid.at(cc) >= 0 && length(grid.center(cc) - p) <= h) return true;
                    }
            return false;
        };
        std::vector<std::size_t> reg_total(out.region_names.size(), 0), reg_missing(out.region_names.size(), 0);
        for (std::size_t i = 0; i < rig.rest_positions.size(); ++i) {
            const auto r = vertex_region(i);
            ++reg_total[r];
            if (!represented(rig.rest_positions[i])) ++reg_missing[r];
        }
        std::vector<std::uint8_t> thin_region(out.region_names.size(), 0);
        for (std::size_t r = 0; r < thin_region.size(); ++r) thin_region[r] = reg_total[r] > 0 && reg_missing[r] * 4 >= reg_total[r];
        std::size_t added = 0;
        const int nbf[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        for (int round = 0; round < 64; ++round) {
            std::set<std::array<int, 3>> grow;
            for (std::size_t i = 0; i < rig.rest_positions.size(); ++i) {
                if (!thin_region[vertex_region(i)]) continue;
                const Vec3 p = rig.rest_positions[i];
                const auto c0 = grid.cell_of(p);
                if (grid.at(c0) >= 0) continue;
                bool covered = false;
                for (int dz = -1; dz <= 1 && !covered; ++dz)
                    for (int dy = -1; dy <= 1 && !covered; ++dy)
                        for (int dx = -1; dx <= 1 && !covered; ++dx) {
                            const std::array<int, 3> cc{c0[0] + dx, c0[1] + dy, c0[2] + dz};
                            if (grid.at(cc) < 0) continue;
                            covered = length(grid.center(cc) - p) <= h;
                        }
                if (covered) continue;
                const int x = c0[0] - grid.lo[0], y = c0[1] - grid.lo[1], z = c0[2] - grid.lo[2];
                if (x < 0 || y < 0 || z < 0 || x >= grid.dim[0] || y >= grid.dim[1] || z >= grid.dim[2]) continue;
                bool adjacent = false;
                for (const auto& d : nbf) adjacent = adjacent || grid.at(c0[0] + d[0], c0[1] + d[1], c0[2] + d[2]) >= 0;
                if (adjacent) grow.insert(c0);
            }
            if (grow.empty()) break;
            for (const auto& c : grow) {
                grid.cell[flat(c[0] - grid.lo[0], c[1] - grid.lo[1], c[2] - grid.lo[2])] = static_cast<std::int32_t>(cells.size());
                cells.push_back(c);
                ++added;
            }
        }
        rep.thin_feature_voxels = added;
    }
    // Keep the largest face-connected component: sub-voxel features (finger
    // tips, hair cards) otherwise become loose fragments that no bone owns.
    {
        std::vector<std::int32_t> comp(cells.size(), -1);
        std::vector<std::size_t> comp_size;
        std::vector<std::int32_t> stack;
        const int nb[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        for (std::size_t s0 = 0; s0 < cells.size(); ++s0) {
            if (comp[s0] >= 0) continue;
            const auto id = static_cast<std::int32_t>(comp_size.size());
            comp_size.push_back(0);
            comp[s0] = id;
            stack.push_back(static_cast<std::int32_t>(s0));
            while (!stack.empty()) {
                const auto c = static_cast<std::size_t>(stack.back());
                stack.pop_back();
                ++comp_size[static_cast<std::size_t>(id)];
                for (const auto& d : nb) {
                    const int x = cells[c][0] - grid.lo[0] + d[0], y = cells[c][1] - grid.lo[1] + d[1], z = cells[c][2] - grid.lo[2] + d[2];
                    if (x < 0 || y < 0 || z < 0 || x >= grid.dim[0] || y >= grid.dim[1] || z >= grid.dim[2]) continue;
                    const std::int32_t o = grid.cell[flat(x, y, z)];
                    if (o < 0 || comp[static_cast<std::size_t>(o)] >= 0) continue;
                    comp[static_cast<std::size_t>(o)] = id;
                    stack.push_back(o);
                }
            }
        }
        const auto keep = static_cast<std::int32_t>(std::max_element(comp_size.begin(), comp_size.end()) - comp_size.begin());
        if (comp_size.size() > 1) {
            std::vector<std::array<int, 3>> kept;
            for (std::size_t c = 0; c < cells.size(); ++c) {
                const std::size_t f = flat(cells[c][0] - grid.lo[0], cells[c][1] - grid.lo[1], cells[c][2] - grid.lo[2]);
                if (comp[c] == keep) {
                    grid.cell[f] = static_cast<std::int32_t>(kept.size());
                    kept.push_back(cells[c]);
                } else {
                    grid.cell[f] = -1;
                }
            }
            rep.dropped_fragment_voxels = cells.size() - kept.size();
            rep.dropped_fragments = comp_size.size() - 1;
            cells = std::move(kept);
        }
    }
    if (cells.size() < 64)
        throw SchemaError("voxelisation produced only " + std::to_string(cells.size())
            + " voxels; the mesh is too thin for voxel_size " + std::to_string(h) + " or is not a closed volume");
    const std::size_t nv = cells.size();
    rep.voxels = nv;

    // ---- depth, layer index, weights ---------------------------------------
    TriGrid tg;
    tg.build(tris, bmin, bmax, std::max(2.0 * h, 0.04));
    std::vector<std::uint32_t> stamp(tris.size(), 0);
    std::vector<TriGrid::Hit> hits;
    out.voxel_depth.resize(nv);
    std::vector<std::array<std::uint16_t, 4>> vjoints(nv, {kNoJoint, kNoJoint, kNoJoint, kNoJoint});
    std::vector<std::array<float, 4>> vweights(nv, {0, 0, 0, 0});
    std::vector<std::uint8_t> surface(nv, 0);
    static const int nb6[6][3] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
    for (std::size_t v = 0; v < nv; ++v)
        for (const auto& d : nb6)
            if (grid.at(cells[v][0] + d[0], cells[v][1] + d[1], cells[v][2] + d[2]) < 0) surface[v] = 1;

    std::vector<double> tris_area(tris.size());
    for (std::size_t i = 0; i < tris.size(); ++i) tris_area[i] = 0.5 * length(cross(tris[i].b - tris[i].a, tris[i].c - tris[i].a)) + 1e-12;
    // Limb of every joint: the chain whose first articulation is at or above it.
    std::vector<int> joint_limb(rig.joints.size(), -1);
    for (std::size_t c = 0; c < schema.chains.size(); ++c) {
        if (schema.chains[c].articulations.empty()) continue;
        int base = -1;
        for (std::size_t ai = 0; ai < schema.articulations.size(); ++ai)
            if (schema.articulations[ai].name == schema.chains[c].articulations.front()) base = rig.find_joint(schema.articulations[ai].joint);
        if (base < 0) continue;
        for (std::size_t j = 0; j < rig.joints.size(); ++j)
            if (static_cast<int>(j) == base || rig.is_descendant(static_cast<int>(j), base)) joint_limb[j] = static_cast<int>(c);
    }
    static const int weight_mode = std::getenv("SARX_BIND_WEIGHT_MODE") ? std::atoi(std::getenv("SARX_BIND_WEIGHT_MODE")) : 2;
    for (std::size_t v = 0; v < nv; ++v) {
        const Vec3 c = grid.center(cells[v]);
        tg.query(tris, c, 1.5 * h, hits, stamp, static_cast<std::uint32_t>(v + 1));
        const TriGrid::Hit* chosen = nullptr;
        for (const auto& hit : hits) {
            if (grid.visible(c, hit.point, 0.9 * h)) { chosen = &hit; break; }
        }
        if (!chosen) {
            chosen = &hits.front();
            ++rep.voxels_without_visible_surface;
        }
        out.voxel_depth[v] = static_cast<float>(hits.front().dist);
        // Weights are the authored weight field restricted to the voxel: the
        // kernel-weighted mean over the visible skin within one voxel size of
        // the centre (SARX-4R2). A single nearest surface point, the SARX-2
        // rule, gives a hand voxel the weights of whichever finger happens to
        // be closest. Voxels deeper than one voxel size keep the nearest
        // visible point.
        std::vector<std::pair<std::uint16_t, double>> acc;
        std::size_t used = 0;
        auto add_hit = [&](const TriGrid::Hit& hit, double scale) {
            const Tri& t = tris[hit.tri];
            const std::uint32_t vi[3] = {t.ia, t.ib, t.ic};
            const double bw[3] = {hit.u, hit.v, hit.w};
            for (int corner = 0; corner < 3; ++corner)
                for (int k = 0; k < 4; ++k) {
                    const double w = scale * bw[corner] * rig.vertex_weights[vi[corner]][static_cast<std::size_t>(k)];
                    if (w <= 0.0) continue;
                    const std::uint16_t j = rig.vertex_joints[vi[corner]][static_cast<std::size_t>(k)];
                    std::size_t slot = 0;
                    for (; slot < used; ++slot)
                        if (acc[slot].first == j) break;
                    if (slot == used) { acc.push_back({j, 0.0}); ++used; }
                    acc[slot].second += w;
                }
        };
        const double reach = h;
        if (weight_mode == 0 || chosen->dist >= reach) {
            add_hit(*chosen, 1.0);
        } else {
            for (const auto& hit : hits) {
                if (hit.dist >= reach) break;
                if (&hit != chosen && !grid.visible(c, hit.point, 0.9 * h)) continue;
                const double k = 1.0 - hit.dist / reach;
                add_hit(hit, k * k * tris_area[hit.tri]);
            }
            if (used == 0) add_hit(*chosen, 1.0);
        }
        // A voxel of one limb is not driven by another limb's bones: where the
        // dominant joint belongs to a limb, weight on other limbs is dropped.
        if (used > 0) {
            std::size_t top = 0;
            for (std::size_t k = 1; k < used; ++k)
                if (acc[k].second > acc[top].second || (acc[k].second == acc[top].second && acc[k].first < acc[top].first)) top = k;
            const int own = joint_limb[acc[top].first];
            if (own >= 0)
                for (std::size_t k = 0; k < used; ++k)
                    if (joint_limb[acc[k].first] >= 0 && joint_limb[acc[k].first] != own) acc[k].second = 0.0;
        }
        std::sort(acc.begin(), acc.begin() + static_cast<std::ptrdiff_t>(used), [](const auto& a, const auto& b) {
            return a.second != b.second ? a.second > b.second : a.first < b.first;
        });
        used = std::min<std::size_t>(used, 4);
        double sum = 0.0;
        for (std::size_t k = 0; k < used; ++k) sum += acc[k].second;
        for (std::size_t k = 0; k < used; ++k) {
            vjoints[v][k] = acc[k].first;
            vweights[v][k] = static_cast<float>(acc[k].second / sum);
        }
    }
    if (weight_mode >= 2) {
        // Second pass: every skin vertex is owned by one voxel (the nearest
        // centre within one voxel size, preferring a voxel whose dominant
        // joint influences the vertex, so touching body parts do not trade
        // skin); a voxel that owns skin carries the area-weighted mean of the
        // authored weights of that skin.
        std::vector<double> vertex_area(rig.rest_positions.size(), 0.0);
        for (std::size_t i = 0; i < tris.size(); ++i) {
            vertex_area[tris[i].ia] += tris_area[i] / 3.0;
            vertex_area[tris[i].ib] += tris_area[i] / 3.0;
            vertex_area[tris[i].ic] += tris_area[i] / 3.0;
        }
        std::vector<std::map<std::uint16_t, double>> owned(nv);
        for (std::size_t i = 0; i < rig.rest_positions.size(); ++i) {
            if (vertex_area[i] <= 0.0) continue;
            const Vec3 p = rig.rest_positions[i];
            const auto c0 = grid.cell_of(p);
            double best = 1e300;
            std::int32_t owner = -1;
            for (int dz = -1; dz <= 1; ++dz)
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx) {
                        const std::array<int, 3> cc{c0[0] + dx, c0[1] + dy, c0[2] + dz};
                        const std::int32_t v = grid.at(cc[0], cc[1], cc[2]);
                        if (v < 0) continue;
                        double d = length(grid.center(cc) - p);
                        if (d > h) continue;
                        bool influenced = false;
                        for (int k = 0; k < 4; ++k)
                            influenced = influenced || (rig.vertex_weights[i][static_cast<std::size_t>(k)] > 0.0f
                                && rig.vertex_joints[i][static_cast<std::size_t>(k)] == vjoints[static_cast<std::size_t>(v)][0]);
                        if (!influenced) d += 10.0;
                        if (d < best) { best = d; owner = v; }
                    }
            if (owner < 0) continue;
            for (int k = 0; k < 4; ++k)
                if (rig.vertex_weights[i][static_cast<std::size_t>(k)] > 0.0f)
                    owned[static_cast<std::size_t>(owner)][rig.vertex_joints[i][static_cast<std::size_t>(k)]] += vertex_area[i] * rig.vertex_weights[i][static_cast<std::size_t>(k)];
        }
        for (std::size_t v = 0; v < nv; ++v) {
            if (owned[v].empty()) continue;
            std::vector<std::pair<std::uint16_t, double>> acc(owned[v].begin(), owned[v].end());
            std::sort(acc.begin(), acc.end(), [](const auto& a, const auto& b) { return a.second != b.second ? a.second > b.second : a.first < b.first; });
            // Authored blend weights are kept as authored here (an earlier
            // variant dropped other-limb weight and cost the inner thighs
            // 1-2 mm p95; the >25% foreign-limb gate holds without it).
            std::sort(acc.begin(), acc.end(), [](const auto& a, const auto& b) { return a.second != b.second ? a.second > b.second : a.first < b.first; });
            const std::size_t used = std::min<std::size_t>(acc.size(), 4);
            double sum = 0.0;
            for (std::size_t k = 0; k < used; ++k) sum += acc[k].second;
            if (sum <= 0.0) continue;
            vjoints[v] = {kNoJoint, kNoJoint, kNoJoint, kNoJoint};
            vweights[v] = {0, 0, 0, 0};
            for (std::size_t k = 0; k < used; ++k) {
                if (acc[k].second <= 0.0) break;
                vjoints[v][k] = acc[k].first;
                vweights[v][k] = static_cast<float>(acc[k].second / sum);
            }
        }
    }

    // ---- skeleton segments ---------------------------------------------------
    struct Segment {
        int owner;
        Vec3 a, b;
    };
    std::vector<Segment> segments;
    for (std::size_t j = 0; j < nj; ++j) {
        const int p = rig.joints[j].parent;
        if (p < 0 || !rig.is_descendant(p, root)) continue;
        if (out.joint_region[static_cast<std::size_t>(p)] == kNoRegion) continue;
        if (schema.regions[out.joint_region[static_cast<std::size_t>(p)]].bone_fraction <= 0.0) continue;
        const Vec3 a = rig.rest_joint_position(p), b = rig.rest_joint_position(static_cast<int>(j));
        if (length(b - a) < 1e-6) continue;
        segments.push_back({p, a, b});
    }

    std::vector<Tissue> tissue(nv, Tissue::Muscle);
    std::vector<std::int32_t> bone_owner(nv, -1);
    std::vector<float> bone_axis_dist(nv, 1e9f), bone_radius(nv, 0.0f);
    // Voxels on a segment's one-voxel axis chain. These stay bone even when
    // they touch the surface (subcutaneous bone such as shin, clavicle,
    // ankle) so the skeleton remains connected, unless the region opts out.
    std::vector<std::uint8_t> bone_chain(nv, 0);
    auto depth_at = [&](const Vec3& p) {
        const std::int32_t v = grid.at_point(p);
        return v < 0 ? 0.0 : static_cast<double>(out.voxel_depth[static_cast<std::size_t>(v)]);
    };
    auto claim_bone = [&](std::int32_t v, int owner, double dist, double radius, bool chain = false) {
        if (v < 0) return;
        const auto vi = static_cast<std::size_t>(v);
        if (chain && schema.regions[out.joint_region[static_cast<std::size_t>(owner)]].surface_bone) bone_chain[vi] = 1;
        if (dist < bone_axis_dist[vi]) {
            bone_axis_dist[vi] = static_cast<float>(dist);
            bone_owner[vi] = owner;
            bone_radius[vi] = static_cast<float>(radius);
        }
    };
    for (const Segment& s : segments) {
        const double frac = schema.regions[out.joint_region[static_cast<std::size_t>(s.owner)]].bone_fraction;
        const double len = length(s.b - s.a);
        // (a) one-voxel 6-connected chain along the axis.
        const int steps = std::max(1, static_cast<int>(std::ceil(len / (0.25 * h))));
        std::array<int, 3> prev = grid.cell_of(s.a);
        claim_bone(grid.at(prev), s.owner, 0.0, 0.5 * h, true);
        for (int i = 1; i <= steps; ++i) {
            const std::array<int, 3> cur = grid.cell_of(s.a + (s.b - s.a) * (static_cast<double>(i) / steps));
            std::array<int, 3> walk = prev;
            for (int k = 0; k < 3; ++k) {
                while (walk[static_cast<std::size_t>(k)] != cur[static_cast<std::size_t>(k)]) {
                    walk[static_cast<std::size_t>(k)] += cur[static_cast<std::size_t>(k)] > walk[static_cast<std::size_t>(k)] ? 1 : -1;
                    claim_bone(grid.at(walk), s.owner, 0.0, 0.5 * h, true);
                }
            }
            prev = cur;
        }
        // (b) thickness-proportional shaft.
        const double rmax_guess = 0.9 * frac * 0.5 * extent;
        const int pad = static_cast<int>(std::ceil(std::min(rmax_guess, 0.2) / h)) + 1;
        const auto ca = grid.cell_of(s.a), cb = grid.cell_of(s.b);
        for (int z = std::min(ca[2], cb[2]) - pad; z <= std::max(ca[2], cb[2]) + pad; ++z)
            for (int y = std::min(ca[1], cb[1]) - pad; y <= std::max(ca[1], cb[1]) + pad; ++y)
                for (int x = std::min(ca[0], cb[0]) - pad; x <= std::max(ca[0], cb[0]) + pad; ++x) {
                    const std::int32_t v = grid.at(x, y, z);
                    if (v < 0) continue;
                    const Vec3 c = grid.center({x, y, z});
                    const Vec3 q = closest_on_segment(c, s.a, s.b);
                    const double radius = frac * depth_at(q);
                    const double d = length(c - q);
                    if (d <= radius) claim_bone(v, s.owner, d, radius);
                }
    }

    // Articulation pivots for the tendon zone.
    std::vector<int> articulation_joint;
    for (const auto& a : schema.articulations) {
        const int j = rig.find_joint(a.joint);
        if (j < 0) throw SchemaError("articulation '" + a.name + "' names joint '" + a.joint + "' which is not in rig '" + rig.name + "'");
        if (!rig.is_descendant(j, root) || j == root)
            throw SchemaError("articulation '" + a.name + "': joint must be a strict descendant of root_joint");
        articulation_joint.push_back(j);
    }

    struct ResolvedOrgan { Tissue tissue; Vec3 center, radii; };
    std::vector<ResolvedOrgan> organs;
    for (const auto& o : schema.organs) {
        const int j = rig.find_joint(o.joint);
        if (j < 0) throw SchemaError("organ (" + std::string(tissue_name(o.tissue)) + ") names unknown joint '" + o.joint + "'");
        organs.push_back({o.tissue, rig.rest_joint_position(j) + o.center, o.radii});
    }
    struct ResolvedShell { int joint; Vec3 center, radii; double thickness; };
    std::vector<ResolvedShell> shells;
    for (const auto& o : schema.bone_shells) {
        const int j = rig.find_joint(o.joint);
        if (j < 0) throw SchemaError("bone_shell names unknown joint '" + o.joint + "'");
        shells.push_back({j, rig.rest_joint_position(j) + o.center, o.radii, o.thickness});
    }

    for (std::size_t v = 0; v < nv; ++v) {
        const Vec3 c = grid.center(cells[v]);
        const double depth = out.voxel_depth[v];
        if (surface[v] && !bone_chain[v]) { tissue[v] = Tissue::Skin; continue; }
        if (bone_owner[v] >= 0) {
            const bool marrow = bone_radius[v] > h && bone_axis_dist[v] < schema.marrow_fraction * bone_radius[v];
            tissue[v] = marrow ? Tissue::Marrow : Tissue::Bone;
            continue;
        }
        bool done = false;
        for (const auto& s : shells) {
            const Vec3 d = c - s.center;
            const double q = std::sqrt((d.x / s.radii.x) * (d.x / s.radii.x) + (d.y / s.radii.y) * (d.y / s.radii.y)
                + (d.z / s.radii.z) * (d.z / s.radii.z));
            const double rmin = std::min({s.radii.x, s.radii.y, s.radii.z});
            if (q <= 1.0 && q >= 1.0 - std::max(s.thickness, 1.05 * h) / rmin) {
                tissue[v] = Tissue::Bone;
                bone_owner[v] = s.joint;
                done = true;
                break;
            }
        }
        if (done) continue;
        for (const auto& o : organs) {
            const Vec3 d = c - o.center;
            if ((d.x / o.radii.x) * (d.x / o.radii.x) + (d.y / o.radii.y) * (d.y / o.radii.y)
                + (d.z / o.radii.z) * (d.z / o.radii.z) <= 1.0) {
                tissue[v] = o.tissue;
                done = true;
                break;
            }
        }
        if (done) continue;
        for (const int j : articulation_joint) {
            if (length(c - rig.rest_joint_position(j)) <= std::max(schema.tendon_half_length, 1.2 * h)) {
                tissue[v] = Tissue::Tendon;
                done = true;
                break;
            }
        }
        if (done) continue;
        tissue[v] = depth < schema.skin_thickness + schema.fat_thickness + 0.5 * h ? Tissue::Fat : Tissue::Muscle;
    }

    // Bone is rigid: bind bone/marrow voxels to one joint only - the joint
    // whose bone they were generated from, or (bone shells such as the rib
    // cage) the joint with the largest transferred weight. Blended bone would
    // be bent by animation and then straightened by the rigid bone solver as
    // soon as it became dynamic, tearing the tissue around it.
    for (std::size_t v = 0; v < nv; ++v) {
        if (tissue[v] != Tissue::Bone && tissue[v] != Tissue::Marrow) continue;
        int owner = bone_owner[v];
        if (owner < 0) {
            int best = -1;
            for (int k = 0; k < 4; ++k) {
                const auto ks = static_cast<std::size_t>(k);
                if (vjoints[v][ks] == kNoJoint || vweights[v][ks] <= 0.0f) continue;
                if (best < 0 || vweights[v][ks] > vweights[v][static_cast<std::size_t>(best)]) best = k;
            }
            if (best < 0) continue;
            owner = vjoints[v][static_cast<std::size_t>(best)];
        }
        vjoints[v] = {static_cast<std::uint16_t>(owner), kNoJoint, kNoJoint, kNoJoint};
        vweights[v] = {1.0f, 0.0f, 0.0f, 0.0f};
    }

    // ---- assemble description ------------------------------------------------
    AnatomyDesc& desc = out.desc;
    desc.origin = {};
    desc.voxel_size = h;
    for (const auto& j : rig.joints) desc.joint_names.push_back(j.name);
    desc.root_joints = {static_cast<std::uint16_t>(root)};
    desc.voxels.resize(nv);
    out.voxel_region.resize(nv);
    const TissueTable table = default_tissue_table();
    std::vector<std::size_t> region_count(out.region_names.size(), 0);
    for (std::size_t v = 0; v < nv; ++v) {
        AnatomyVoxelDesc& d = desc.voxels[v];
        d.cell = {cells[v][0], cells[v][1], cells[v][2]};
        d.tissue = tissue[v];
        d.joints = vjoints[v];
        d.weights = vweights[v];
        float sum = 0.0f;
        for (int k = 0; k < 4; ++k) sum += d.weights[static_cast<std::size_t>(k)];
        rep.max_weight_sum_error = std::max(rep.max_weight_sum_error, static_cast<double>(std::fabs(sum - 1.0f)));
        // Region = region of the dominant joint; joints above the root fall
        // back to the root's region.
        std::uint16_t r = out.joint_region[d.joints[0]];
        if (r == kNoRegion) r = out.joint_region[static_cast<std::size_t>(root)];
        out.voxel_region[v] = r;
        ++region_count[r];
        // Slack skin over articulations tears later than taut skin.
        if (tissue[v] == Tissue::Skin)
            for (const int j : articulation_joint)
                if (length(grid.center(cells[v]) - rig.rest_joint_position(j)) < 2.5 * schema.tendon_half_length) d.tear_scale = 2.0f;
        const auto ti = static_cast<std::size_t>(tissue[v]);
        ++rep.voxels_by_tissue[ti];
        const double m = table[ti].density * h * h * h;
        rep.mass_by_tissue[ti] += m;
        rep.mass += m;
        if (tissue[v] == Tissue::Bone || tissue[v] == Tissue::Marrow) ++rep.bone_voxels;
    }
    for (std::size_t r = 0; r < region_count.size(); ++r) {
        rep.voxels_by_region.emplace_back(out.region_names[r], region_count[r]);
        if (region_count[r] == 0)
            rep.warnings.push_back("region '" + out.region_names[r] + "' owns no voxels at voxel_size " + std::to_string(h));
    }

    // ---- audits ----------------------------------------------------------------
    // Rest-pose consistency: LBS with identity skinning must reproduce rest.
    {
        const auto world = rig_world_transforms(rig, rig_rest_pose(rig));
        const auto skin = rig_skinning_transforms(rig, world);
        for (std::size_t v = 0; v < nv; ++v) {
            const Vec3 c = grid.center(cells[v]);
            Vec3 p{};
            for (int k = 0; k < 4; ++k)
                if (vjoints[v][static_cast<std::size_t>(k)] != kNoJoint)
                    p += skin[vjoints[v][static_cast<std::size_t>(k)]].apply(c) * static_cast<double>(vweights[v][static_cast<std::size_t>(k)]);
            rep.rest_pose_error = std::max(rep.rest_pose_error, length(p - c));
        }
    }
    // Alias suspects: the dominant joint's bone must be reachable in-solid.
    {
        std::vector<std::vector<int>> children(nj);
        for (std::size_t j = 0; j < nj; ++j)
            if (rig.joints[j].parent >= 0) children[static_cast<std::size_t>(rig.joints[j].parent)].push_back(static_cast<int>(j));
        for (std::size_t v = 0; v < nv; ++v) {
            const int j = vjoints[v][0];
            const Vec3 c = grid.center(cells[v]);
            Vec3 best = rig.rest_joint_position(j);
            double bd = length(c - best);
            for (const int ch : children[static_cast<std::size_t>(j)]) {
                const Vec3 q = closest_on_segment(c, rig.rest_joint_position(j), rig.rest_joint_position(ch));
                if (length(c - q) < bd) { bd = length(c - q); best = q; }
            }
            if (!grid.visible(c, best, 1.5 * h)) ++rep.alias_suspects;
        }
    }
    // Skeleton connectivity (bone/marrow voxels, 6-neighbour).
    {
        std::vector<std::int32_t> comp(nv, -1);
        std::vector<std::uint8_t> joint_has_bone(nj, 0);
        std::int32_t ncomp = 0;
        std::vector<std::size_t> stack;
        for (std::size_t v = 0; v < nv; ++v) {
            if (tissue[v] != Tissue::Bone && tissue[v] != Tissue::Marrow) continue;
            joint_has_bone[vjoints[v][0]] = 1;
            if (comp[v] >= 0) continue;
            comp[v] = ncomp;
            stack.push_back(v);
            while (!stack.empty()) {
                const std::size_t a = stack.back();
                stack.pop_back();
                for (const auto& d : nb6) {
                    const std::int32_t b = grid.at(cells[a][0] + d[0], cells[a][1] + d[1], cells[a][2] + d[2]);
                    if (b < 0 || comp[static_cast<std::size_t>(b)] >= 0) continue;
                    if (tissue[static_cast<std::size_t>(b)] != Tissue::Bone && tissue[static_cast<std::size_t>(b)] != Tissue::Marrow) continue;
                    comp[static_cast<std::size_t>(b)] = ncomp;
                    stack.push_back(static_cast<std::size_t>(b));
                }
            }
            ++ncomp;
        }
        rep.skeleton_components = static_cast<std::size_t>(ncomp);
        // Which bone-bearing joints are not connected to the root's bone?
        {
            std::vector<std::int32_t> joint_comp(nj, -1);
            std::int32_t root_comp = -1;
            std::vector<std::size_t> root_votes(static_cast<std::size_t>(ncomp), 0);
            for (std::size_t v = 0; v < nv; ++v)
                if (comp[v] >= 0 && vjoints[v][0] == static_cast<std::uint16_t>(root)) ++root_votes[static_cast<std::size_t>(comp[v])];
            for (std::int32_t c = 0; c < ncomp; ++c)
                if (root_votes[static_cast<std::size_t>(c)] > 0
                    && (root_comp < 0 || root_votes[static_cast<std::size_t>(c)] > root_votes[static_cast<std::size_t>(root_comp)]))
                    root_comp = c;
            std::vector<std::uint8_t> connected(nj, 0);
            for (std::size_t v = 0; v < nv; ++v)
                if (comp[v] >= 0 && comp[v] == root_comp) connected[vjoints[v][0]] = 1;
            for (std::size_t j = 0; j < nj; ++j)
                if (joint_has_bone[j] && !connected[j]) rep.joints_off_skeleton.push_back(rig.joints[j].name);
        }
        for (const Segment& s : segments)
            if (!joint_has_bone[static_cast<std::size_t>(s.owner)]) {
                const std::string& n = rig.joints[static_cast<std::size_t>(s.owner)].name;
                if (std::find(rep.joints_without_bone.begin(), rep.joints_without_bone.end(), n) == rep.joints_without_bone.end())
                    rep.joints_without_bone.push_back(n);
            }
        if (!joint_has_bone[static_cast<std::size_t>(root)])
            throw SchemaError("root_joint '" + schema.root_joint + "' owns no bone voxels at voxel_size " + std::to_string(h)
                + "; rig authority needs root bone (check region bone_fraction and that the joint lies inside the mesh)");
    }

    // ---- articulations and chains -------------------------------------------
    for (std::size_t ai = 0; ai < schema.articulations.size(); ++ai) {
        const SchemaArticulation& sa = schema.articulations[ai];
        BoundArticulation ba;
        ba.name = sa.name;
        ba.joint = articulation_joint[ai];
        ba.parent_joint = rig.joints[static_cast<std::size_t>(ba.joint)].parent;
        ba.pivot = rig.rest_joint_position(ba.joint);
        const Vec3 parent_pos = rig.rest_joint_position(ba.parent_joint);
        const double plen = length(ba.pivot - parent_pos);
        ba.path_origin = plen < 3.0 * h ? parent_pos : ba.pivot - (ba.pivot - parent_pos) * 0.8;
        double best_len = 0.0;
        for (const int ch : rig.children_of(ba.joint)) {
            const double l = length(rig.rest_joint_position(ch) - ba.pivot);
            if (l > best_len) { best_len = l; ba.distal_joint = ch; }
        }
        Vec3 bone_dir{};
        ba.distal_rest = ba.distal_joint >= 0 ? rig.rest_joint_position(ba.distal_joint) : ba.pivot;
        if (ba.distal_joint >= 0) {
            bone_dir = normalized(rig.rest_joint_position(ba.distal_joint) - ba.pivot);
            ba.path_end = ba.pivot + bone_dir * std::clamp(0.3 * best_len, 1.5 * h, 0.10);
        } else {
            bone_dir = normalized(ba.pivot - parent_pos);
            ba.path_end = ba.pivot + bone_dir * 1.5 * h;
        }
        for (const SchemaDof& sd : sa.dofs) {
            BoundDof bd;
            bd.name = sd.name;
            bd.axis = sd.axis;
            bd.min_angle = sd.min_angle;
            bd.max_angle = sd.max_angle;
            bd.torque_positive = sd.torque_positive;
            bd.torque_negative = sd.torque_negative;
            if (length(sd.side_positive) > 0.5) {
                bd.side_positive = sd.side_positive;
            } else {
                const Vec3 derived = cross(sd.axis, bone_dir);
                bd.side_positive = length(derived) > 0.3 ? normalized(derived) : Vec3{};
            }
            ba.dofs.push_back(bd);
        }
        out.articulations.push_back(std::move(ba));
    }

    // Skeleton description for the articulated solver (SARX-4R1): hierarchy,
    // rest pivots and the authored passive range of every articulation.
    desc.joint_parents.resize(rig.joints.size());
    desc.joint_rest_positions.resize(rig.joints.size());
    for (std::size_t jn = 0; jn < rig.joints.size(); ++jn) {
        desc.joint_parents[jn] = rig.joints[jn].parent;
        desc.joint_rest_positions[jn] = rig.rest_joint_position(static_cast<int>(jn));
    }
    for (const auto& a : out.articulations)
        for (const auto& d : a.dofs) desc.joint_limits.push_back({static_cast<std::uint16_t>(a.joint), d.axis, d.min_angle, d.max_angle});
    for (const SchemaChain& sc : schema.chains) {
        BoundChain bc;
        bc.name = sc.name;
        bc.type = sc.type;
        bc.side = sc.side;
        int prev_joint = -1;
        for (const std::string& an : sc.articulations) {
            const int a = out.find_articulation(an);
            if (a < 0) throw SchemaError("chain '" + sc.name + "' names unknown articulation '" + an + "'");
            const int j = out.articulations[static_cast<std::size_t>(a)].joint;
            if (prev_joint >= 0 && !rig.is_descendant(j, prev_joint))
                throw SchemaError("chain '" + sc.name + "': articulation '" + an + "' is not distal to the previous one");
            prev_joint = j;
            bc.articulations.push_back(a);
        }
        bc.effector_joint = rig.find_joint(sc.effector_joint);
        if (bc.effector_joint >= 0) bc.effector_rest = rig.rest_joint_position(bc.effector_joint);
        if (bc.effector_joint < 0 || !rig.is_descendant(bc.effector_joint, prev_joint))
            throw SchemaError("chain '" + sc.name + "': effector_joint '" + sc.effector_joint + "' must be at or below the last articulation");
        for (const std::string& rn : sc.contact_regions) {
            const int r = out.find_region(rn);
            if (r < 0) throw SchemaError("chain '" + sc.name + "' names unknown contact region '" + rn + "'");
            if (region_count[static_cast<std::size_t>(r)] == 0)
                throw SchemaError("chain '" + sc.name + "': contact region '" + rn + "' owns no voxels at voxel_size " + std::to_string(h));
            bc.contact_regions.push_back(static_cast<std::uint16_t>(r));
        }
        out.chains.push_back(std::move(bc));
    }

    // ---- limb bond groups ---------------------------------------------------------
    // Tissue of two different limbs that touches in the rest pose (inner
    // thighs, a hand resting on a hip) must not be fused by lattice bonds.
    for (std::size_t c = 0; c < out.chains.size(); ++c) {
        const int base = out.articulations[static_cast<std::size_t>(out.chains[c].articulations.front())].joint;
        for (std::size_t v = 0; v < nv; ++v) {
            const int pj = desc.voxels[v].joints[0];
            if (pj == base || rig.is_descendant(pj, base)) desc.voxels[v].bond_group = static_cast<std::uint8_t>(c + 1);
        }
    }

    // ---- digest -----------------------------------------------------------------
    std::uint64_t dg = fnv1a64(&h, sizeof h);
    for (std::size_t v = 0; v < nv; ++v) {
        const auto& d = desc.voxels[v];
        dg = fnv1a64(d.cell.data(), sizeof d.cell, dg);
        dg = fnv1a64(&d.tissue, 1, dg);
        dg = fnv1a64(d.joints.data(), sizeof d.joints, dg);
        dg = fnv1a64(d.weights.data(), sizeof d.weights, dg);
        dg = fnv1a64(&out.voxel_region[v], sizeof(std::uint16_t), dg);
        dg = fnv1a64(&d.bond_group, 1, dg);
    }
    rep.digest = dg;
    rep.build_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    return out;
}

} // namespace sarx
