#include <cstdio>
#include <cstdlib>
#include "sarx/anatomical_runtime.hpp"

#include "sarx/rig_asset.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace sarx {
namespace {

constexpr std::uint32_t kNoVoxel = std::numeric_limits<std::uint32_t>::max();
constexpr std::size_t kNoBond = std::numeric_limits<std::size_t>::max();

bool hard_tissue(Tissue t) { return t == Tissue::Bone || t == Tissue::Marrow; }

Vec3 any_perpendicular(const Vec3& n) {
    const Vec3 basis = std::fabs(n.x) < 0.8 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    return normalized(cross(n, basis));
}

} // namespace

const char* anatomy_event_kind_name(AnatomyEventKind kind) {
    switch (kind) {
    case AnatomyEventKind::DamageApplied: return "damage_applied";
    case AnatomyEventKind::IslandSplit: return "island_split";
    case AnatomyEventKind::RigRevoked: return "rig_revoked";
    case AnatomyEventKind::RegionLost: return "region_lost";
    case AnatomyEventKind::Tear: return "tear";
    case AnatomyEventKind::RigReacquired: return "rig_reacquired";
    }
    return "?";
}

const char* region_condition_name(RegionCondition c) {
    switch (c) {
    case RegionCondition::Intact: return "intact";
    case RegionCondition::Damaged: return "damaged";
    case RegionCondition::PartlyDetached: return "partly_detached";
    case RegionCondition::Lost: return "lost";
    }
    return "?";
}

JointTransform interpolate_joint_transform(const JointTransform& a, const JointTransform& b, double t) {
    if (t <= 0.0) return a;
    if (t >= 1.0) return b;
    const Rotation ra = affine_rotation(a), rb = affine_rotation(b);
    const Rotation r = slerp(ra, rb, t);
    // Residual (scale/shear) = R^-1 * M, blended linearly.
    const JointTransform ia = affine_from_trs({}, conjugate(ra), {1, 1, 1});
    const JointTransform ib = affine_from_trs({}, conjugate(rb), {1, 1, 1});
    JointTransform la = a, lb = b;
    la.t = {};
    lb.t = {};
    const JointTransform sa = compose(ia, la), sb = compose(ib, lb);
    JointTransform s;
    for (std::size_t i = 0; i < 9; ++i) s.m[i] = sa.m[i] + (sb.m[i] - sa.m[i]) * t;
    JointTransform out = compose(affine_from_trs({}, r, {1, 1, 1}), s);
    out.t = a.t + (b.t - a.t) * t;
    return out;
}

HumanoidRegionTable humanoid_anatomy_regions(const AnatomyDesc& desc) {
    HumanoidRegionTable t;
    t.region_names = desc.joint_names;
    t.joint_region.resize(desc.joint_names.size());
    for (std::size_t j = 0; j < desc.joint_names.size(); ++j) t.joint_region[j] = static_cast<std::uint16_t>(j);
    return t;
}

AnatomicalRuntime::AnatomicalRuntime(const BoundAnatomy& bound, AnatomicalRuntimeConfig config)
    : body_(bound.desc), config_(config) {
    region_names_ = bound.region_names;
    voxel_region_ = bound.voxel_region;
    // Rig-bound bodies are articulated (SARX-4R1): rigid ball joints at the
    // rig pivots, joints enabled (the AnatomyStepConfig default).
    init({}, {});
}

AnatomicalRuntime::AnatomicalRuntime(const AnatomyDesc& desc, std::vector<std::string> region_names,
                                     std::vector<std::uint16_t> joint_region, AnatomicalRuntimeConfig config)
    : body_(desc), config_(config) {
    init(std::move(region_names), std::move(joint_region));
}

void AnatomicalRuntime::init(std::vector<std::string> region_names, std::vector<std::uint16_t> joint_region) {
    const auto n = static_cast<std::uint32_t>(body_.voxel_count());
    if (voxel_region_.empty()) {
        if (region_names.empty()) throw std::invalid_argument("AnatomicalRuntime: at least one region is required");
        if (joint_region.size() != body_.joint_count())
            throw std::invalid_argument("AnatomicalRuntime: joint_region must have one entry per rig joint");
        region_names_ = std::move(region_names);
        voxel_region_.resize(n);
        for (std::uint32_t v = 0; v < n; ++v) {
            const std::uint16_t j = body_.voxel_primary_joint(v);
            std::uint16_t r = j == kNoJoint ? kNoRegion : joint_region[j];
            if (r == kNoRegion || r >= region_names_.size()) r = 0;
            voxel_region_[v] = r;
        }
    }
    if (voxel_region_.size() != n) throw std::invalid_argument("AnatomicalRuntime: voxel_region size mismatch");
    body_.set_sim_mode(config_.mode);
    voxel_island_.assign(n, kNoAnatomyIsland);
    region_lost_reported_.assign(region_names_.size(), 0);
    pose_target_.assign(body_.joint_count(), JointTransform{});
    pose_prev_ = pose_target_;

    // Rest skeleton: bone connected to the root bone through bone.
    rest_skeletal_.assign(n, 0);
    {
        const auto& roots = body_.root_joints();
        std::vector<std::uint32_t> queue;
        for (std::uint32_t v = 0; v < n; ++v) {
            if (!hard_tissue(body_.voxel_tissue(v))) continue;
            if (std::find(roots.begin(), roots.end(), body_.voxel_primary_joint(v)) == roots.end()) continue;
            rest_skeletal_[v] = 1;
            queue.push_back(v);
        }
        for (std::size_t head = 0; head < queue.size(); ++head) {
            const std::uint32_t v = queue[head];
            for (int axis = 0; axis < 3; ++axis)
                for (int dir = 0; dir < 2; ++dir) {
                    const std::uint32_t o = body_.neighbor(v, axis, dir);
                    if (o == kNoVoxel || rest_skeletal_[o] || !hard_tissue(body_.voxel_tissue(o))) continue;
                    rest_skeletal_[o] = 1;
                    queue.push_back(o);
                }
        }
    }

    regions_.assign(region_names_.size(), {});
    for (std::size_t r = 0; r < regions_.size(); ++r) regions_[r].name = region_names_[r];
    seen_topology_revision_ = std::numeric_limits<std::uint64_t>::max();
    sync_topology(0, {});
    revision_ = 0;
    events_.clear();
    next_event_id_ = 1;
    for (auto& island : islands_) {
        island.created_by_event = 0;
        island.parent = kNoAnatomyIsland;
    }
}

AnatomyEvent& AnatomicalRuntime::emit(AnatomyEventKind kind, std::uint64_t command_id) {
    AnatomyEvent e;
    e.id = next_event_id_++;
    e.tick = tick_;
    e.command_id = command_id;
    e.kind = kind;
    events_.push_back(e);
    return events_.back();
}

int AnatomicalRuntime::find_region(const std::string& name) const {
    for (std::size_t i = 0; i < region_names_.size(); ++i)
        if (region_names_[i] == name) return static_cast<int>(i);
    return -1;
}

const AnatomyRegionState& AnatomicalRuntime::region_state(const std::string& name) const {
    const int r = find_region(name);
    if (r < 0) throw std::out_of_range("unknown anatomical region '" + name + "'");
    return regions_[static_cast<std::size_t>(r)];
}

const AnatomyIsland* AnatomicalRuntime::find_island(AnatomyIslandId id) const {
    for (const auto& i : islands_)
        if (i.id == id) return &i;
    return nullptr;
}

std::vector<std::uint32_t> AnatomicalRuntime::island_voxels(AnatomyIslandId id) const {
    std::vector<std::uint32_t> out;
    for (std::uint32_t v = 0; v < voxel_island_.size(); ++v)
        if (voxel_island_[v] == id && id != kNoAnatomyIsland) out.push_back(v);
    return out;
}

bool AnatomicalRuntime::voxel_attached(std::uint32_t v) const {
    if (!body_.voxel_alive(v) || voxel_island_[v] != rig_island_ || rig_island_ == kNoAnatomyIsland) return false;
    return body_.voxel_rig_enabled(v) || body_.rig_released();
}

std::vector<AnatomicalAvailability> AnatomicalRuntime::anatomy_availability() const {
    std::vector<AnatomicalAvailability> out;
    out.reserve(regions_.size());
    for (const auto& r : regions_) {
        AnatomicalAvailability a;
        a.region = r.name;
        a.total_voxels = r.total_voxels;
        a.attached_voxels = r.attached_voxels;
        out.push_back(std::move(a));
    }
    return out;
}

// ---------------------------------------------------------------------------
// Pose / stepping
// ---------------------------------------------------------------------------

void AnatomicalRuntime::set_pose(const std::vector<JointTransform>& joints) {
    if (joints.size() != body_.joint_count())
        throw std::invalid_argument("AnatomicalRuntime::set_pose: joint count does not match the rig");
    pose_target_ = joints;
    if (!pose_initialised_) {
        pose_prev_ = joints;
        pose_initialised_ = true;
    }
}

void AnatomicalRuntime::snap_to_pose() {
    body_.set_pose(pose_target_);
    body_.snap_to_pose();
    pose_prev_ = pose_target_;
    refresh_islands_kinematics();
}

void AnatomicalRuntime::release_rig() {
    if (body_.rig_released()) return;
    body_.release_rig();
    ++revision_;
    auto& e = emit(AnatomyEventKind::RigRevoked, 0);
    e.island = rig_island_;
    e.count = body_.stats().live_voxels;
    refresh_regions(0);
}

void AnatomicalRuntime::reacquire_rig(const std::vector<JointTransform>& pose, double blend_time) {
    if (!body_.rig_released()) return;
    set_pose(pose);
    pose_prev_ = pose;
    body_.set_pose(pose);
    body_.reacquire_rig(blend_time);
    if (body_.rig_released()) return;  // no root component left
    sync_topology(0, {});
    auto& e = emit(AnatomyEventKind::RigReacquired, 0);
    e.island = rig_island_;
    refresh_regions(0);
}

void AnatomicalRuntime::step(double dt) {
    ++tick_;
    const int n = std::max(1, config_.pose_substeps);
    for (int s = 0; s < n; ++s) {
        if (n == 1) {
            body_.set_pose(pose_target_);
        } else {
            std::vector<JointTransform> mid(pose_target_.size());
            const double t = static_cast<double>(s + 1) / n;
            for (std::size_t j = 0; j < mid.size(); ++j) mid[j] = interpolate_joint_transform(pose_prev_[j], pose_target_[j], t);
            body_.set_pose(mid);
        }
        body_.step(dt / n, config_.step);
        if (!body_.recent_tears().empty()) {
            auto& e = emit(AnatomyEventKind::Tear, 0);
            e.count = body_.recent_tears().size();
            e.position = body_.recent_tears().front().position;
        }
    }
    pose_prev_ = pose_target_;
    if (body_.topology_revision() != seen_topology_revision_) sync_topology(0, {});
    // Sleeping body: nothing moved, island kinematics are unchanged (SARX-4R7).
    if (!body_.last_step_slept()) refresh_islands_kinematics();
}

// ---------------------------------------------------------------------------
// Damage
// ---------------------------------------------------------------------------

AnatomyDamageResult AnatomicalRuntime::apply_damage(const AnatomyDamage& command) {
    AnatomyDamageResult result;
    result.command_id = next_command_id_++;
    command_log_.push_back({result.command_id, tick_, command});
    const std::uint64_t first_event = next_event_id_;
    const std::size_t islands_before = islands_.size();
    std::size_t released_before = 0;
    for (std::uint32_t v = 0; v < body_.voxel_count(); ++v)
        if (body_.voxel_alive(v) && !body_.voxel_rig_enabled(v)) ++released_before;
    const std::size_t alive_before = body_.stats().live_voxels;
    Vec3 where{};

    // 1. Evaluate geometry and update material state / connectivity.
    switch (command.kind) {
    case AnatomyDamageKind::Blade: {
        const BladeResult r = body_.apply_blade(command.blade);
        result.bonds_parted = r.bonds_parted;
        result.bonds_damaged = r.bonds_damaged;
        result.parted_by_tissue = r.parted_by_tissue;
        result.energy_spent = r.energy_spent;
        result.lodged = r.lodged;
        where = r.stop_point;
        break;
    }
    case AnatomyDamageKind::CutDisk: {
        const CutDiskDamage& d = command.disk;
        const Vec3 n = normalized(d.normal);
        if (length(n) < 0.5 || !(d.radius > 0.0)) break;
        Vec3 w = d.travel - n * dot(d.travel, n);
        w = length(w) > 1e-9 ? normalized(w) : any_perpendicular(n);
        const Vec3 u = normalized(cross(n, w));
        BladeStroke s;
        s.poses = {{d.center - u * d.radius - w * d.radius, d.center + u * d.radius - w * d.radius},
                   {d.center - u * d.radius + w * d.radius, d.center + u * d.radius + w * d.radius}};
        s.energy = d.energy;
        s.sharpness = d.sharpness;
        s.momentum_transfer = 0.0;
        const BladeResult r = body_.apply_blade(s);
        result.bonds_parted = r.bonds_parted;
        result.bonds_damaged = r.bonds_damaged;
        result.parted_by_tissue = r.parted_by_tissue;
        result.energy_spent = r.energy_spent;
        result.lodged = r.lodged;
        where = d.center;
        break;
    }
    case AnatomyDamageKind::Bullet: {
        const BulletResult r = body_.apply_bullet(command.bullet);
        result.bonds_parted = r.bonds_broken;
        result.voxels_destroyed = r.voxels_destroyed;
        result.energy_spent = r.energy_in - r.energy_out;
        result.lodged = r.lodged;
        result.exited = r.exited;
        where = r.entry;
        break;
    }
    case AnatomyDamageKind::Crush: {
        const CrushDamage& d = command.crush;
        if (!(d.radius > 0.0)) break;
        where = d.center;
        body_.activate_sphere(d.center, d.radius);
        const double r2 = d.radius * d.radius;
        std::vector<std::size_t> hit;
        for (std::size_t b = 0; b < body_.bond_count(); ++b) {
            if (!body_.bond_active(b)) continue;
            const Vec3 mid = (body_.voxel_center(body_.bond_voxel_a(b)) + body_.voxel_center(body_.bond_voxel_b(b))) * 0.5;
            if (length_squared(mid - d.center) <= r2) hit.push_back(b);
        }
        if (!hit.empty() && d.energy > 0.0) {
            const double each = d.energy / static_cast<double>(hit.size());
            for (const std::size_t b : hit) {
                const float before = body_.bond_hp(b);
                const Tissue ta = body_.voxel_tissue(body_.bond_voxel_a(b)), tb = body_.voxel_tissue(body_.bond_voxel_b(b));
                if (body_.damage_bond(b, each)) {
                    ++result.bonds_parted;
                    const auto& tt = body_.tissues();
                    const Tissue weaker = tt[static_cast<std::size_t>(ta)].cut_hp <= tt[static_cast<std::size_t>(tb)].cut_hp ? ta : tb;
                    ++result.parted_by_tissue[static_cast<std::size_t>(weaker)];
                    result.energy_spent += before;
                } else {
                    ++result.bonds_damaged;
                    result.energy_spent += each;
                }
            }
        }
        std::vector<std::uint32_t> struck;
        double struck_mass = 0.0;
        const double core2 = (d.core_fraction * d.radius) * (d.core_fraction * d.radius);
        for (std::uint32_t v = 0; v < body_.voxel_count(); ++v) {
            if (!body_.voxel_alive(v)) continue;
            const double q = length_squared(body_.voxel_center(v) - d.center);
            if (d.core_fraction > 0.0 && q <= core2) {
                body_.destroy_voxel(v);
                ++result.voxels_destroyed;
            } else if (q <= r2) {
                struck.push_back(v);
                struck_mass += body_.voxel_mass(v);
            }
        }
        if (struck_mass > 0.0 && length(d.impulse) > 0.0)
            for (const std::uint32_t v : struck) body_.apply_voxel_impulse(v, d.impulse * (body_.voxel_mass(v) / struck_mass));
        break;
    }
    case AnatomyDamageKind::Strain: {
        result.bonds_parted = body_.tear_overstretched();
        break;
    }
    }

    // 2. Emit the command event, then 3. update islands, authority, regions.
    {
        auto& e = emit(AnatomyEventKind::DamageApplied, result.command_id);
        e.count = result.bonds_parted + result.voxels_destroyed;
        e.position = where;
    }
    if (result.bonds_parted > 0 || result.bonds_damaged > 0 || result.voxels_destroyed > 0) ++revision_;
    if (body_.topology_revision() != seen_topology_revision_) {
        sync_topology(result.command_id, where);
    } else if (result.bonds_damaged > 0) {
        refresh_regions(result.command_id);
    }
    refresh_islands_kinematics();

    result.islands_created = islands_.size() > islands_before ? islands_.size() - islands_before : 0;
    std::size_t released_after = 0;
    for (std::uint32_t v = 0; v < body_.voxel_count(); ++v)
        if (body_.voxel_alive(v) && !body_.voxel_rig_enabled(v)) ++released_after;
    const std::size_t destroyed = alive_before - body_.stats().live_voxels;
    result.voxels_destroyed = std::max(result.voxels_destroyed, destroyed);
    result.voxels_released = released_after > released_before ? released_after - released_before : 0;
    result.first_event = first_event;
    result.last_event = next_event_id_ - 1;
    return result;
}

AnatomyDamageResult AnatomicalRuntime::apply_damage(const DamageCommand& command) {
    const double joules = config_.legacy_energy_joules;
    switch (command.kind) {
    case DamageCommandKind::PlaneCut: {
        CutDiskDamage d;
        d.center = command.plane_cut.center;
        d.normal = command.plane_cut.normal;
        d.radius = command.plane_cut.radius;
        d.energy = command.plane_cut.energy * joules;
        return apply_damage(AnatomyDamage::make_disk(d));
    }
    case DamageCommandKind::Sphere: {
        CrushDamage d;
        d.center = command.sphere.center;
        d.radius = command.sphere.radius;
        d.energy = command.sphere.energy * joules;
        return apply_damage(AnatomyDamage::make_crush(d));
    }
    case DamageCommandKind::Capsule: {
        const CapsuleDamage& c = command.capsule;
        if (c.mode == DamageMode::Cut) {
            // A cutting capsule is a blade whose edge sweeps the capsule
            // axis; its width is the capsule diameter.
            Vec3 n = c.cut_normal;
            const Vec3 axis = c.b - c.a;
            if (length(n) < 1e-9) n = any_perpendicular(normalized(axis));
            const Vec3 side = normalized(cross(normalized(axis), normalized(n)));
            BladeStroke s;
            s.poses = {{c.a - side * c.radius, c.a + side * c.radius}, {c.b - side * c.radius, c.b + side * c.radius}};
            if (length(axis) < 1e-9) return apply_damage(AnatomyDamage::make_strain());
            s.energy = c.energy * joules;
            return apply_damage(AnatomyDamage::make_blade(s));
        }
        // Blunt capsule: crush spheres along the axis.
        const int samples = std::max(1, static_cast<int>(std::ceil(length(c.b - c.a) / std::max(c.radius, 1e-3))));
        AnatomyDamageResult total;
        for (int i = 0; i <= samples; ++i) {
            CrushDamage d;
            d.center = c.a + (c.b - c.a) * (static_cast<double>(i) / samples);
            d.radius = c.radius;
            d.energy = c.energy * joules / (samples + 1);
            const AnatomyDamageResult r = apply_damage(AnatomyDamage::make_crush(d));
            if (i == 0) total = r;
            else {
                total.bonds_parted += r.bonds_parted;
                total.bonds_damaged += r.bonds_damaged;
                total.voxels_destroyed += r.voxels_destroyed;
                total.energy_spent += r.energy_spent;
                total.islands_created += r.islands_created;
                total.voxels_released += r.voxels_released;
                total.last_event = r.last_event;
            }
        }
        return total;
    }
    case DamageCommandKind::Strain:
        return apply_damage(AnatomyDamage::make_strain());
    }
    return {};
}

// ---------------------------------------------------------------------------
// Topology, authority, regions
// ---------------------------------------------------------------------------

void AnatomicalRuntime::sync_topology(std::uint64_t command_id, const Vec3& position) {
    seen_topology_revision_ = body_.topology_revision();
    ++revision_;
    const auto& comps = body_.components();
    const auto n = static_cast<std::uint32_t>(body_.voxel_count());

    struct Child {
        std::size_t component;
        std::size_t size;
        std::uint32_t lowest;
    };
    std::map<AnatomyIslandId, std::vector<Child>> by_parent;
    for (std::size_t c = 0; c < comps.size(); ++c) {
        if (comps[c].voxels.empty()) continue;
        const std::uint32_t lowest = comps[c].voxels.front();
        by_parent[voxel_island_[lowest]].push_back({c, comps[c].voxels.size(), lowest});
    }
    std::map<AnatomyIslandId, AnatomyIsland> previous;
    for (const auto& i : islands_) previous[i.id] = i;

    std::vector<AnatomyIsland> next;
    std::vector<AnatomyIslandId> component_island(comps.size(), kNoAnatomyIsland);
    for (auto& [parent, children] : by_parent) {
        std::sort(children.begin(), children.end(), [](const Child& a, const Child& b) {
            return a.size != b.size ? a.size > b.size : a.lowest < b.lowest;
        });
        for (std::size_t k = 0; k < children.size(); ++k) {
            AnatomyIsland island;
            if (parent != kNoAnatomyIsland && k == 0) {
                island = previous[parent];
            } else {
                island.id = next_island_id_++;
                island.parent = parent;
                island.created_at_tick = tick_;
                auto& e = emit(AnatomyEventKind::IslandSplit, command_id);
                e.island = island.id;
                e.parent = parent;
                e.count = children[k].size;
                e.position = position;
                island.created_by_event = e.id;
            }
            island.voxels = children[k].size;
            island.lowest_voxel = children[k].lowest;
            island.rig_authoritative = comps[children[k].component].rig_authoritative;
            component_island[children[k].component] = island.id;
            next.push_back(island);
        }
    }
    std::sort(next.begin(), next.end(), [](const AnatomyIsland& a, const AnatomyIsland& b) { return a.id < b.id; });
    std::fill(voxel_island_.begin(), voxel_island_.end(), kNoAnatomyIsland);
    for (std::size_t c = 0; c < comps.size(); ++c)
        for (const std::uint32_t v : comps[c].voxels) voxel_island_[v] = component_island[c];
    (void)n;
    islands_ = std::move(next);

    // The rig island keeps its identity through release_rig(): once chosen it
    // only changes if the authoritative component moves to another island.
    AnatomyIslandId authoritative = kNoAnatomyIsland;
    for (const auto& i : islands_)
        if (i.rig_authoritative) authoritative = i.id;
    if (authoritative != kNoAnatomyIsland) rig_island_ = authoritative;
    else if (!body_.rig_released() || find_island(rig_island_) == nullptr) rig_island_ = kNoAnatomyIsland;

    refresh_skeletal_support(command_id);
    refresh_regions(command_id);
}

void AnatomicalRuntime::refresh_skeletal_support(std::uint64_t command_id) {
    if (body_.rig_released() || rig_island_ == kNoAnatomyIsland) return;
    const auto n = static_cast<std::uint32_t>(body_.voxel_count());
    auto in_rig = [&](std::uint32_t v) {
        return body_.voxel_alive(v) && voxel_island_[v] == rig_island_ && body_.voxel_rig_enabled(v);
    };
    auto linked = [&](std::uint32_t v, int axis, int dir) -> std::uint32_t {
        const std::size_t b = body_.bond_across(v, axis, dir);
        if (b == kNoBond || b >= body_.bond_count() || !body_.bond_active(b)) return kNoVoxel;
        return body_.neighbor(v, axis, dir);
    };

    // Bone still connected to the root bone through live bone-bone bonds.
    std::vector<std::uint8_t> attached_bone(n, 0);
    std::vector<std::uint32_t> queue;
    const auto& roots = body_.root_joints();
    for (std::uint32_t v = 0; v < n; ++v) {
        if (!in_rig(v) || !hard_tissue(body_.voxel_tissue(v))) continue;
        if (std::find(roots.begin(), roots.end(), body_.voxel_primary_joint(v)) == roots.end()) continue;
        attached_bone[v] = 1;
        queue.push_back(v);
    }
    for (std::size_t head = 0; head < queue.size(); ++head) {
        const std::uint32_t v = queue[head];
        for (int axis = 0; axis < 3; ++axis)
            for (int dir = 0; dir < 2; ++dir) {
                const std::uint32_t o = linked(v, axis, dir);
                if (o == kNoVoxel || attached_bone[o] || !in_rig(o) || !hard_tissue(body_.voxel_tissue(o))) continue;
                attached_bone[o] = 1;
                queue.push_back(o);
            }
    }
    // Floating bone: was part of the rest skeleton, is not any more.
    std::vector<std::uint32_t> floating;
    for (std::uint32_t v = 0; v < n; ++v)
        if (rest_skeletal_[v] && in_rig(v) && !attached_bone[v]) floating.push_back(v);
    if (floating.empty()) return;

    // Soft tissue follows its nearest bone (hop distance over live bonds);
    // ties go to the attached skeleton.
    std::vector<std::uint8_t> label(n, 255);
    std::vector<std::uint32_t> frontier;
    for (std::uint32_t v = 0; v < n; ++v)
        if (attached_bone[v]) { label[v] = 0; frontier.push_back(v); }
    for (const std::uint32_t v : floating) { label[v] = 1; frontier.push_back(v); }
    for (std::size_t head = 0; head < frontier.size(); ++head) {
        const std::uint32_t v = frontier[head];
        for (int axis = 0; axis < 3; ++axis)
            for (int dir = 0; dir < 2; ++dir) {
                const std::uint32_t o = linked(v, axis, dir);
                if (o == kNoVoxel || label[o] != 255 || !in_rig(o)) continue;
                label[o] = label[v];
                frontier.push_back(o);
            }
    }
    std::vector<std::uint32_t> revoke;
    Vec3 centroid{};
    for (std::uint32_t v = 0; v < n; ++v)
        if (label[v] == 1 && in_rig(v)) {
            revoke.push_back(v);
            centroid += body_.voxel_center(v);
        }
    if (revoke.empty()) return;
    body_.revoke_rig(revoke);
    auto& e = emit(AnatomyEventKind::RigRevoked, command_id);
    e.island = rig_island_;
    e.count = revoke.size();
    e.position = centroid / static_cast<double>(revoke.size());
}

void AnatomicalRuntime::refresh_regions(std::uint64_t command_id) {
    const auto n = static_cast<std::uint32_t>(body_.voxel_count());
    const bool first = regions_.empty() || regions_.front().total_voxels == 0;
    for (auto& r : regions_) {
        if (first) {
            r.total_voxels = 0;
            r.rest_mass = 0.0;
            r.total_bonds = 0;
        }
        r.alive_voxels = r.attached_voxels = 0;
        r.attached_mass = 0.0;
        r.live_bonds = 0;
        r.bond_condition = 0.0;
        r.alive_by_tissue = {};
        r.islands.clear();
    }
    for (std::uint32_t v = 0; v < n; ++v) {
        auto& r = regions_[voxel_region_[v]];
        if (first) {
            ++r.total_voxels;
            r.rest_mass += body_.voxel_mass(v);
        }
        if (!body_.voxel_alive(v)) continue;
        ++r.alive_voxels;
        ++r.alive_by_tissue[static_cast<std::size_t>(body_.voxel_tissue(v))];
        const AnatomyIslandId island = voxel_island_[v];
        if (std::find(r.islands.begin(), r.islands.end(), island) == r.islands.end()) r.islands.push_back(island);
        const bool attached = island == rig_island_ && rig_island_ != kNoAnatomyIsland
            && (body_.voxel_rig_enabled(v) || body_.rig_released());
        if (attached) {
            ++r.attached_voxels;
            r.attached_mass += body_.voxel_mass(v);
        }
    }
    for (std::size_t b = 0; b < body_.bond_count(); ++b) {
        const std::uint16_t ra = voxel_region_[body_.bond_voxel_a(b)];
        if (ra != voxel_region_[body_.bond_voxel_b(b)]) continue;
        auto& r = regions_[ra];
        if (first) ++r.total_bonds;
        if (!body_.bond_active(b)) continue;
        ++r.live_bonds;
        r.bond_condition += body_.bond_max_hp(b) > 0.0f ? body_.bond_hp(b) / body_.bond_max_hp(b) : 1.0;
    }
    for (std::size_t ri = 0; ri < regions_.size(); ++ri) {
        auto& r = regions_[ri];
        std::sort(r.islands.begin(), r.islands.end());
        r.bond_condition = r.total_bonds > 0 ? r.bond_condition / static_cast<double>(r.total_bonds) : 1.0;
        if (r.total_voxels == 0 || r.attached_voxels == 0) r.condition = RegionCondition::Lost;
        else if (r.attached_voxels < r.total_voxels) r.condition = RegionCondition::PartlyDetached;
        else if (r.live_bonds < r.total_bonds || r.bond_condition < 1.0 - 1e-9) r.condition = RegionCondition::Damaged;
        else r.condition = RegionCondition::Intact;
        if (r.condition == RegionCondition::Lost && r.total_voxels > 0 && !region_lost_reported_[ri] && !body_.rig_released()) {
            region_lost_reported_[ri] = 1;
            auto& e = emit(AnatomyEventKind::RegionLost, command_id);
            e.region = static_cast<std::uint16_t>(ri);
            e.count = r.total_voxels;
        }
    }
}

void AnatomicalRuntime::refresh_islands_kinematics() {
    std::map<AnatomyIslandId, std::size_t> index;
    for (std::size_t i = 0; i < islands_.size(); ++i) {
        index[islands_[i].id] = i;
        islands_[i].mass = 0.0;
        islands_[i].center_of_mass = {};
        islands_[i].linear_momentum = {};
        islands_[i].bounds_min = {1e30, 1e30, 1e30};
        islands_[i].bounds_max = {-1e30, -1e30, -1e30};
    }
    // Dense id -> slot table (ids are small and monotonically assigned).
    std::vector<std::int32_t> slot(next_island_id_, -1);
    for (const auto& kv : index) slot[kv.first] = static_cast<std::int32_t>(kv.second);
    for (std::uint32_t v = 0; v < voxel_island_.size(); ++v) {
        const AnatomyIslandId id = voxel_island_[v];
        if (id == kNoAnatomyIsland || !body_.voxel_alive(v)) continue;
        auto& island = islands_[static_cast<std::size_t>(slot[id])];
        const double m = body_.voxel_mass(v);
        Vec3 c, vel;
        body_.voxel_center_velocity(v, c, vel);
        island.mass += m;
        island.center_of_mass += c * m;
        island.linear_momentum += vel * m;
        island.bounds_min = {std::min(island.bounds_min.x, c.x), std::min(island.bounds_min.y, c.y), std::min(island.bounds_min.z, c.z)};
        island.bounds_max = {std::max(island.bounds_max.x, c.x), std::max(island.bounds_max.y, c.y), std::max(island.bounds_max.z, c.z)};
    }
    for (auto& island : islands_)
        if (island.mass > 0.0) island.center_of_mass = island.center_of_mass / island.mass;
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

Json AnatomicalRuntime::snapshot() const {
    Json j = Json::object();
    j.set("tick", tick_).set("revision", revision_);
    const AnatomyStats st = body_.stats();
    Json stats = Json::object();
    stats.set("voxels", st.voxels).set("live_voxels", st.live_voxels).set("bonds", st.bonds)
        .set("live_bonds", st.live_bonds).set("dynamic_voxels", body_.dynamic_voxel_count())
        .set("voxel_size", body_.voxel_size()).set("rig_released", body_.rig_released());
    j.set("stats", stats);
    j.set("rig_island", rig_island_);
    Json islands = Json::array();
    for (const auto& i : islands_) {
        Json o = Json::object();
        o.set("id", i.id).set("parent", i.parent).set("created_by_event", i.created_by_event)
            .set("created_at_tick", i.created_at_tick).set("rig_authoritative", i.rig_authoritative)
            .set("voxels", i.voxels).set("mass", i.mass)
            .set("center_of_mass", Json::array().push(i.center_of_mass.x).push(i.center_of_mass.y).push(i.center_of_mass.z))
            .set("linear_momentum", Json::array().push(i.linear_momentum.x).push(i.linear_momentum.y).push(i.linear_momentum.z));
        islands.push(std::move(o));
    }
    j.set("islands", islands);
    Json regions = Json::array();
    for (const auto& r : regions_) {
        Json o = Json::object();
        o.set("name", r.name).set("condition", region_condition_name(r.condition))
            .set("total_voxels", r.total_voxels).set("alive_voxels", r.alive_voxels)
            .set("attached_voxels", r.attached_voxels).set("attached_fraction", r.attached_fraction())
            .set("rest_mass", r.rest_mass).set("attached_mass", r.attached_mass)
            .set("total_bonds", r.total_bonds).set("live_bonds", r.live_bonds).set("bond_condition", r.bond_condition);
        Json ids = Json::array();
        for (const auto id : r.islands) ids.push(id);
        o.set("islands", ids);
        regions.push(std::move(o));
    }
    j.set("regions", regions);
    Json events = Json::array();
    for (const auto& e : events_) {
        Json o = Json::object();
        o.set("id", e.id).set("tick", e.tick).set("command", e.command_id).set("kind", anatomy_event_kind_name(e.kind))
            .set("island", e.island).set("parent", e.parent).set("count", e.count);
        if (e.region != kNoRegion) o.set("region", region_names_[e.region]);
        events.push(std::move(o));
    }
    j.set("events", events);
    j.set("commands", command_log_.size());
    j.set("topology_digest", hex64(topology_digest())).set("state_digest", hex64(state_digest()));
    return j;
}

std::uint64_t AnatomicalRuntime::topology_digest() const {
    std::uint64_t h = fnv1a64(voxel_island_.data(), voxel_island_.size() * sizeof(AnatomyIslandId));
    for (std::uint32_t v = 0; v < body_.voxel_count(); ++v) {
        const std::uint8_t flags = static_cast<std::uint8_t>((body_.voxel_alive(v) ? 1 : 0) | (body_.voxel_rig_enabled(v) ? 2 : 0));
        h = fnv1a64(&flags, 1, h);
    }
    for (std::size_t b = 0; b < body_.bond_count(); ++b) {
        const std::uint8_t a = body_.bond_active(b) ? 1 : 0;
        h = fnv1a64(&a, 1, h);
    }
    for (const auto& e : events_) {
        const std::uint64_t f[6] = {e.id, e.tick, e.command_id, static_cast<std::uint64_t>(e.kind),
                                    (static_cast<std::uint64_t>(e.island) << 32) | e.parent, e.count};
        h = fnv1a64(f, sizeof f, h);
    }
    return h;
}

std::uint64_t AnatomicalRuntime::state_digest() const {
    std::uint64_t h = topology_digest();
    const std::uint64_t s = body_.state_hash();
    return fnv1a64(&s, sizeof s, h);
}

} // namespace sarx
