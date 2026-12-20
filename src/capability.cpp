#include "sarx/capability.hpp"

#include <map>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <unordered_map>

namespace sarx {
namespace {

bool hard_tissue(Tissue t) { return t == Tissue::Bone || t == Tissue::Marrow; }
bool contractile(Tissue t) { return t == Tissue::Muscle || t == Tissue::Tendon; }

CapabilityStatus worst(CapabilityStatus a, CapabilityStatus b) {
    auto rank = [](CapabilityStatus s) {
        switch (s) {
        case CapabilityStatus::Viable: return 0;
        case CapabilityStatus::Degraded: return 1;
        case CapabilityStatus::Invalid: return 2;
        case CapabilityStatus::Unknown: return 3;
        }
        return 3;
    };
    return rank(a) >= rank(b) ? a : b;
}

std::string pct(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.0f%%", 100.0 * v);
    return buf;
}

} // namespace

const char* capability_status_name(CapabilityStatus s) {
    switch (s) {
    case CapabilityStatus::Viable: return "viable";
    case CapabilityStatus::Degraded: return "degraded";
    case CapabilityStatus::Invalid: return "invalid";
    case CapabilityStatus::Unknown: return "unknown";
    }
    return "?";
}

const ActuatorState* CapabilitySnapshot::find_actuator(const std::string& name) const {
    for (const auto& a : actuators)
        if (a.name == name) return &a;
    return nullptr;
}
const ActionAssessment* CapabilitySnapshot::find_action(const std::string& name) const {
    for (const auto& a : actions)
        if (a.action == name) return &a;
    return nullptr;
}
const ChainCapability* CapabilitySnapshot::find_chain(const std::string& name) const {
    for (const auto& c : chains)
        if (c.name == name) return &c;
    return nullptr;
}

double CapabilitySnapshot::torque_limit(int dof, int direction) const {
    // Fail closed: an incomplete snapshot or an unknown DOF grants nothing.
    if (!complete || dof < 0) return 0.0;
    const std::size_t i = static_cast<std::size_t>(dof) * 2 + (direction < 0 ? 1 : 0);
    if (i >= actuators.size()) return 0.0;
    const ActuatorState& a = actuators[i];
    if (a.status == CapabilityStatus::Unknown) return 0.0;
    return a.available_torque;
}

Json CapabilitySnapshot::to_json() const {
    Json j = Json::object();
    j.set("tick", tick).set("anatomy_revision", anatomy_revision).set("complete", complete)
        .set("rig_released", rig_released).set("attached_mass", attached_mass)
        .set("center_of_mass", Json::array().push(center_of_mass.x).push(center_of_mass.y).push(center_of_mass.z));
    Json rs = Json::array();
    for (const auto& r : regions) {
        Json o = Json::object();
        o.set("name", r.name).set("status", capability_status_name(r.status)).set("intact_fraction", r.intact_fraction)
            .set("attached_fraction", r.attached_fraction).set("bond_condition", r.bond_condition);
        rs.push(std::move(o));
    }
    j.set("regions", rs);
    Json as = Json::array();
    for (const auto& a : actuators) {
        Json o = Json::object();
        o.set("name", a.name).set("status", capability_status_name(a.status)).set("direction", a.direction)
            .set("nominal_torque", a.nominal_torque).set("available_torque", a.available_torque)
            .set("capacity", a.capacity).set("f_loadpath", a.f_loadpath).set("f_origin", a.f_origin)
            .set("f_insertion", a.f_insertion).set("f_joint", a.f_joint).set("f_integrity", a.f_integrity)
            .set("shared_cuff", a.shared_cuff).set("soft_anchor", a.soft_anchor).set("rest_voxels", a.rest_voxels).set("connected_voxels", a.connected_voxels).set("reason", a.reason);
        as.push(std::move(o));
    }
    j.set("actuators", as);
    Json js = Json::array();
    for (const auto& a : joints) {
        Json o = Json::object();
        o.set("name", a.name).set("status", capability_status_name(a.status)).set("bone_continuity", a.bone_continuity)
            .set("distal_shaft", a.distal_shaft).set("load_capacity", a.load_capacity)
            .set("distal_attached", a.distal_attached).set("distal_island", a.distal_island).set("reason", a.reason);
        Json st = Json::array();
        for (const double s : a.stiffness) st.push(s);
        o.set("stiffness", st);
        js.push(std::move(o));
    }
    j.set("joints", js);
    Json cs = Json::array();
    for (const auto& c : chains) {
        Json o = Json::object();
        o.set("name", c.name).set("type", c.type).set("status", capability_status_name(c.status))
            .set("effector_fraction", c.effector_fraction).set("support_capacity", c.support_capacity)
            .set("motor_capacity", c.motor_capacity).set("reach", c.reach)
            .set("unmodelled_actuators", static_cast<double>(c.unmodelled_actuators)).set("reason", c.reason);
        cs.push(std::move(o));
    }
    j.set("chains", cs);
    Json xs = Json::array();
    for (const auto& a : actions) {
        Json o = Json::object();
        o.set("action", a.action).set("status", capability_status_name(a.status)).set("bound", a.bound).set("reason", a.reason);
        xs.push(std::move(o));
    }
    j.set("actions", xs);
    return j;
}

int CapabilityModel::find_actuator(const std::string& name) const {
    for (std::size_t i = 0; i < actuators_.size(); ++i)
        if (actuators_[i].name == name) return static_cast<int>(i);
    return -1;
}

std::vector<std::uint32_t> CapabilityModel::actuator_boundary_bonds(std::size_t actuator, std::size_t boundary) const {
    std::vector<std::uint32_t> out;
    for (const auto& c : actuators_[actuator].crossings)
        if (c.through && static_cast<std::size_t>(c.boundary) == boundary) out.push_back(c.bond);
    return out;
}

int CapabilityModel::find_dof(const std::string& name) const {
    for (std::size_t i = 0; i < dofs_.size(); ++i)
        if (dofs_[i].name == name) return static_cast<int>(i);
    return -1;
}

CapabilityModel::CapabilityModel(const BoundAnatomy& bound, const AnatomicalRuntime& rest, CapabilityThresholds thresholds)
    : thresholds_(thresholds) {
    const AnatomyBody& body = rest.body();
    const double h = body.voxel_size();
    const auto nv = static_cast<std::uint32_t>(body.voxel_count());

    articulation_dofs_.resize(bound.articulations.size());
    for (std::size_t ai = 0; ai < bound.articulations.size(); ++ai) {
        const BoundArticulation& art = bound.articulations[ai];

        // ---- joint geometry --------------------------------------------
        JointGeometry jg;
        jg.name = art.name;
        std::vector<std::uint8_t> distal_mark(nv, 0);
        for (std::size_t b = 0; b < body.bond_count(); ++b) {
            const std::uint32_t va = body.bond_voxel_a(b), vb = body.bond_voxel_b(b);
            if (!hard_tissue(body.voxel_tissue(va)) || !hard_tissue(body.voxel_tissue(vb))) continue;
            const bool da = body.voxel_primary_joint(va) == art.joint, db = body.voxel_primary_joint(vb) == art.joint;
            if (da == db) continue;
            const std::uint32_t distal = da ? va : vb, proximal = da ? vb : va;
            // The other side must be proximal anatomy (not one of the
            // joint's own children).
            if (body.voxel_primary_joint(proximal) != art.parent_joint
                && length(body.voxel_rest_center(proximal) - art.pivot) > length(body.voxel_rest_center(distal) - art.distal_rest))
                continue;
            if (length(body.voxel_rest_center(distal) - art.pivot) > length(body.voxel_rest_center(distal) - art.distal_rest)
                && art.distal_joint >= 0)
                continue;
            jg.across_bonds.push_back(static_cast<std::uint32_t>(b));
            if (!distal_mark[distal]) {
                distal_mark[distal] = 1;
                jg.distal_bone.push_back(distal);
            }
        }
        if (jg.across_bonds.empty()) {
            // Capsular articulation (SARX-4R3): the two bones do not touch at
            // this resolution (Quaternius ankle at 2.5 cm). The load path is
            // the tissue that spans the joint: live bonds between distal-
            // segment and parent-segment voxels within 3 h of the pivot, as in
            // the articulated solver's capsular joints. With no such tissue
            // the joint stays Unknown (fail closed).
            for (std::size_t b = 0; b < body.bond_count(); ++b) {
                const std::uint32_t va = body.bond_voxel_a(b), vb = body.bond_voxel_b(b);
                const int ja = body.voxel_primary_joint(va), jb = body.voxel_primary_joint(vb);
                const bool da = ja == art.joint, db = jb == art.joint;
                if (da == db) continue;
                const std::uint32_t distal = da ? va : vb, proximal = da ? vb : va;
                if (body.voxel_primary_joint(proximal) != art.parent_joint) continue;
                if (length(body.voxel_rest_center(distal) - art.pivot) > 3.0 * h) continue;
                jg.across_bonds.push_back(static_cast<std::uint32_t>(b));
                if (!distal_mark[distal]) {
                    distal_mark[distal] = 1;
                    jg.distal_bone.push_back(distal);
                }
            }
            jg.capsular = !jg.across_bonds.empty();
        }
        if (art.distal_joint >= 0) {
            const Vec3 dir = normalized(art.distal_rest - art.pivot);
            const double len = length(art.distal_rest - art.pivot);
            auto slice_of = [&](std::uint32_t v) {
                return static_cast<std::int32_t>(std::floor(dot(body.voxel_rest_center(v) - art.pivot, dir) / h));
            };
            const auto max_slice = static_cast<std::int32_t>(std::floor(len / h));
            jg.shaft_rest.assign(static_cast<std::size_t>(std::max(0, max_slice)), 0);
            for (std::size_t b = 0; b < body.bond_count(); ++b) {
                const std::uint32_t va = body.bond_voxel_a(b), vb = body.bond_voxel_b(b);
                if (!hard_tissue(body.voxel_tissue(va)) || !hard_tissue(body.voxel_tissue(vb))) continue;
                if (body.voxel_primary_joint(va) != art.joint || body.voxel_primary_joint(vb) != art.joint) continue;
                const std::int32_t sa = slice_of(va), sb = slice_of(vb);
                if (sa == sb) continue;
                const std::int32_t k = std::min(sa, sb);
                if (k < 0 || k >= static_cast<std::int32_t>(jg.shaft_rest.size())) continue;
                jg.shaft_cross.push_back({static_cast<std::uint32_t>(b), k});
                ++jg.shaft_rest[static_cast<std::size_t>(k)];
            }
        }
        if (std::getenv("SARX_CAP_DEBUG")) {
            std::map<std::string, int> hist;
            for (std::uint32_t v = 0; v < nv; ++v) {
                const double d = length(body.voxel_rest_center(v) - art.pivot);
                if (d > 2.5 * h) continue;
                const int pj = body.voxel_primary_joint(v);
                hist[std::string(pj == art.joint ? "dist" : pj == art.parent_joint ? "par" : "oth") + "/" + tissue_name(body.voxel_tissue(v))]++;
            }
            std::fprintf(stderr, "pivot %s capsular=%d across=%zu:", art.name.c_str(), jg.capsular ? 1 : 0, jg.across_bonds.size());
            for (const auto& [k, c] : hist) std::fprintf(stderr, " %s=%d", k.c_str(), c);
            std::fprintf(stderr, "\n");
        }
        joints_.push_back(std::move(jg));

        // ---- actuator geometry -----------------------------------------
        std::vector<std::uint8_t> rig_distal(bound.joint_parent.size(), 0);
        for (std::size_t j = 0; j < rig_distal.size(); ++j)
            rig_distal[j] = static_cast<int>(j) == art.joint || bound.joint_is_descendant(static_cast<int>(j), art.joint);
        const double l1 = length(art.pivot - art.path_origin), l2 = length(art.path_end - art.pivot);
        std::vector<std::uint8_t> proximal(bound.joint_parent.size(), 0);
        for (int j = art.parent_joint; j >= 0; j = bound.joint_parent[static_cast<std::size_t>(j)]) proximal[static_cast<std::size_t>(j)] = 1;
        // Radius of the distal limb about the path (bounds how much of a
        // broad proximal body, e.g. the trunk, counts as this actuator).
        double limb_radius = 2.0 * h;
        for (std::uint32_t v = 0; v < nv; ++v) {
            if (body.voxel_primary_joint(v) != art.joint) continue;
            const Vec3 p = body.voxel_rest_center(v);
            const double t = l2 > 1e-9 ? std::clamp(dot(p - art.pivot, art.path_end - art.pivot) / (l2 * l2), 0.0, 1.0) : 0.0;
            if (dot(p - art.pivot, art.path_end - art.pivot) > l2 * l2) continue;
            limb_radius = std::max(limb_radius, length(p - (art.pivot + (art.path_end - art.pivot) * t)));
        }
        for (std::size_t di = 0; di < art.dofs.size(); ++di) {
            const BoundDof& dof = art.dofs[di];
            const int dof_index = static_cast<int>(dofs_.size());
            dofs_.push_back({static_cast<int>(ai), static_cast<int>(di), dof.name});
            articulation_dofs_[ai].push_back(dof_index);
            auto build = [&](int direction, bool split) {
                ActuatorGeometry g;
                g.name = dof.name + (direction > 0 ? "+" : "-");
                g.articulation = static_cast<int>(ai);
                g.dof = dof_index;
                g.direction = direction;
                g.shared_cuff = !split;
                g.nominal_torque = direction > 0 ? dof.torque_positive : dof.torque_negative;
                const Vec3 side = dof.side_positive * static_cast<double>(direction);
                std::unordered_map<std::uint32_t, std::uint32_t> local;
                std::vector<std::uint32_t> soft_origin, soft_insertion;
                std::vector<double> param;
                for (std::uint32_t v = 0; v < nv; ++v) {
                    if (!contractile(body.voxel_tissue(v))) continue;
                    const std::uint16_t pj = body.voxel_primary_joint(v);
                    // Distal segment tissue, or tissue of the proximal body
                    // (the parent segment and its ancestors) close to the path.
                    const bool distal_owner = pj == art.joint;
                    if (!distal_owner && !proximal[pj]) continue;
                    const Vec3 p = body.voxel_rest_center(v);
                    // Closest point on the two-segment path.
                    double t1 = l1 > 1e-9 ? dot(p - art.path_origin, art.pivot - art.path_origin) / (l1 * l1) : 0.0;
                    double t2 = l2 > 1e-9 ? dot(p - art.pivot, art.path_end - art.pivot) / (l2 * l2) : 0.0;
                    const Vec3 q1 = art.path_origin + (art.pivot - art.path_origin) * std::clamp(t1, 0.0, 1.0);
                    const Vec3 q2 = art.pivot + (art.path_end - art.pivot) * std::clamp(t2, 0.0, 1.0);
                    const bool first = length(p - q1) <= length(p - q2);
                    const Vec3 q = first ? q1 : q2;
                    const double t = first ? t1 : t2;
                    // Outside the path's extent (beyond either end cap).
                    if ((first && t < -0.02) || (!first && t > 1.02)) continue;
                    if (!distal_owner && pj != art.parent_joint && length(p - q) > limb_radius) continue;
                    if (split && dot(p - q, side) <= 0.0) continue;
                    const double s = first ? std::clamp(t1, 0.0, 1.0) * l1 : l1 + std::clamp(t2, 0.0, 1.0) * l2;
                    local.emplace(v, static_cast<std::uint32_t>(g.voxels.size()));
                    g.voxels.push_back(v);
                    param.push_back(s);
                }
                if (g.voxels.size() < thresholds_.min_actuator_voxels) {
                    g.unmodelled_reason = "only " + std::to_string(g.voxels.size())
                        + " muscle/tendon voxels on this actuator path at the current resolution";
                    return g;
                }
                g.slice.resize(g.voxels.size());
                std::int32_t smin = std::numeric_limits<std::int32_t>::max(), smax = std::numeric_limits<std::int32_t>::min();
                for (std::size_t i = 0; i < g.voxels.size(); ++i) {
                    g.slice[i] = static_cast<std::int32_t>(std::floor(param[i] / h));
                    smin = std::min(smin, g.slice[i]);
                    smax = std::max(smax, g.slice[i]);
                }
                for (auto& s : g.slice) s -= smin;
                const std::int32_t slices = smax - smin + 1;
                if (slices < 3) {
                    g.unmodelled_reason = "actuator path spans fewer than 3 voxel slices at the current resolution";
                    return g;
                }
                g.adjacency.resize(g.voxels.size());
                g.rest_cross.assign(static_cast<std::size_t>(slices - 1), 0);
                for (std::size_t b = 0; b < body.bond_count(); ++b) {
                    const std::uint32_t va = body.bond_voxel_a(b), vb = body.bond_voxel_b(b);
                    const auto fa = local.find(va), fb = local.find(vb);
                    const bool ia = fa != local.end(), ib = fb != local.end();
                    if (ia && ib) {
                        g.internal_bonds.push_back(static_cast<std::uint32_t>(b));
                        g.adjacency[fa->second].push_back({fb->second, static_cast<std::uint32_t>(b)});
                        g.adjacency[fb->second].push_back({fa->second, static_cast<std::uint32_t>(b)});
                        const std::int32_t sa = g.slice[fa->second], sb = g.slice[fb->second];
                        // Around the bend of the path a bond can span more than one
                        // slice boundary: it carries load across each of them.
                        for (std::int32_t k = std::min(sa, sb); k < std::max(sa, sb); ++k)
                            g.crossings.push_back({static_cast<std::uint32_t>(b), fa->second, fb->second, k, false});
                    } else if (ia != ib) {
                        // Anchors: actuator tissue bonded to the segments it
                        // spans. Bone anchors are preferred; the soft lists
                        // are the fallback where the limb is too thin for a
                        // muscle-on-bone bond to exist at this resolution.
                        const std::uint32_t other = ia ? vb : va;
                        const bool distal_side = rig_distal[body.voxel_primary_joint(other)] != 0;
                        if (hard_tissue(body.voxel_tissue(other))) (distal_side ? g.insertion_bonds : g.origin_bonds).push_back(static_cast<std::uint32_t>(b));
                        else if (distal_side != (body.voxel_primary_joint(ia ? va : vb) == art.joint))
                            (distal_side ? soft_insertion : soft_origin).push_back(static_cast<std::uint32_t>(b));
                    }
                }
                if (g.insertion_bonds.empty()) { g.insertion_bonds = soft_insertion; g.soft_insertion = !soft_insertion.empty(); }
                if (g.origin_bonds.empty()) { g.origin_bonds = soft_origin; g.soft_origin = !soft_origin.empty(); }
                for (std::uint32_t i = 0; i < g.voxels.size(); ++i) {
                    if (g.slice[i] <= 0) g.start.push_back(i);
                    if (g.slice[i] >= slices - 1) g.end.push_back(i);
                }
                // Rest through-set and rest crossing counts.
                auto flood = [&](const std::vector<std::uint32_t>& seeds) {
                    std::vector<std::uint8_t> seen(g.voxels.size(), 0);
                    std::vector<std::uint32_t> q = seeds;
                    for (const auto s : seeds) seen[s] = 1;
                    for (std::size_t head = 0; head < q.size(); ++head)
                        for (const auto& e : g.adjacency[q[head]])
                            if (!seen[e.first]) { seen[e.first] = 1; q.push_back(e.first); }
                    return seen;
                };
                const auto a = flood(g.start), bset = flood(g.end);
                std::size_t through = 0;
                for (std::size_t i = 0; i < g.voxels.size(); ++i) through += a[i] && bset[i];
                for (auto& c : g.crossings)
                    if (a[c.a] && bset[c.a] && a[c.b] && bset[c.b]) { c.through = true; ++g.rest_cross[static_cast<std::size_t>(c.boundary)]; }
                if (std::getenv("SARX_CAP_DEBUG")) {
                    std::fprintf(stderr, "%s split=%d voxels=%zu slices=%d through=%zu start=%zu end=%zu cross:", g.name.c_str(), split, g.voxels.size(), slices, through, g.start.size(), g.end.size());
                    for (const auto c : g.rest_cross) std::fprintf(stderr, " %u", c);
                    std::vector<int> per(static_cast<std::size_t>(slices), 0);
                    for (const auto sl : g.slice) ++per[static_cast<std::size_t>(sl)];
                    std::fprintf(stderr, " | per-slice:");
                    for (const int n : per) std::fprintf(stderr, " %d", n);
                    std::fprintf(stderr, "\n");
                }
                bool every_boundary = through >= thresholds_.min_actuator_voxels;
                for (const auto c : g.rest_cross) every_boundary = every_boundary && c > 0;
                if (!every_boundary) {
                    g.unmodelled_reason = "actuator tissue is not continuous from origin to insertion in the rest anatomy";
                } else if (g.origin_bonds.empty() || g.insertion_bonds.empty()) {
                    g.unmodelled_reason = std::string("actuator has no ") + (g.origin_bonds.empty() ? "origin" : "insertion")
                        + " anchor to bone in the rest anatomy at the current resolution";
                } else {
                    g.modelled = true;
                }
                if (std::getenv("SARX_CAP_DEBUG"))
                    std::fprintf(stderr, "  %s origin=%zu insertion=%zu soft_o=%zu soft_i=%zu -> %s\n", g.name.c_str(), g.origin_bonds.size(), g.insertion_bonds.size(), soft_origin.size(), soft_insertion.size(), g.modelled ? "modelled" : g.unmodelled_reason.c_str());
                return g;
            };
            const bool can_split = length(dof.side_positive) > 0.5;
            for (const int direction : {+1, -1}) {
                ActuatorGeometry g = build(direction, can_split);
                if (!g.modelled && can_split) {
                    // One side of the joint carries too little tissue at this
                    // resolution: fall back to the undivided cuff around the
                    // joint (the direction then shares tissue with its
                    // antagonist; reported as shared_cuff).
                    ActuatorGeometry whole = build(direction, false);
                    if (whole.modelled) g = std::move(whole);
                }
                actuators_.push_back(std::move(g));
            }
        }
    }

    for (const auto& r : rest.region_states()) rest_region_attached_.push_back(r.attached_voxels);
    for (const BoundChain& bc : bound.chains) {
        ChainGeometry cg;
        cg.name = bc.name;
        cg.type = bc.type;
        cg.articulations = bc.articulations;
        cg.contact_regions = bc.contact_regions;
        Vec3 prev = bound.articulations[static_cast<std::size_t>(bc.articulations.front())].pivot;
        for (std::size_t i = 1; i < bc.articulations.size(); ++i) {
            const Vec3 p = bound.articulations[static_cast<std::size_t>(bc.articulations[i])].pivot;
            cg.reach += length(p - prev);
            prev = p;
        }
        cg.reach += length(bc.effector_rest - prev);
        for (const auto r : bc.contact_regions) cg.rest_attached += rest.region_states()[r].attached_voxels;
        chains_.push_back(std::move(cg));
    }
}

CapabilitySnapshot CapabilityModel::evaluate(const AnatomicalRuntime& runtime, bool prospective) const {
    const AnatomyBody& body = runtime.body();
    CapabilitySnapshot snap;
    snap.tick = runtime.tick();
    snap.anatomy_revision = runtime.revision();
    snap.rig_released = body.rig_released() && !prospective;

    auto bond_weight = [&](std::uint32_t b) -> double {
        if (!body.bond_active(b)) return 0.0;
        if (!runtime.voxel_attached(body.bond_voxel_a(b)) || !runtime.voxel_attached(body.bond_voxel_b(b))) return 0.0;
        const float mx = body.bond_max_hp(b);
        return mx > 0.0f ? std::clamp(static_cast<double>(body.bond_hp(b) / mx), 0.0, 1.0) : 1.0;
    };

    // ---- regions, mass ---------------------------------------------------
    for (const auto& r : runtime.region_states()) {
        RegionCapability rc;
        rc.name = r.name;
        rc.intact_fraction = r.total_voxels > 0 ? static_cast<double>(r.alive_voxels) / static_cast<double>(r.total_voxels) : 0.0;
        const std::size_t rest_att = snap.regions.size() < rest_region_attached_.size() ? rest_region_attached_[snap.regions.size()] : 0;
        rc.attached_fraction = rest_att > 0 ? std::min(1.0, static_cast<double>(r.attached_voxels) / static_cast<double>(rest_att)) : 0.0;
        rc.bond_condition = r.bond_condition;
        if (rest_att == 0) rc.status = CapabilityStatus::Unknown;
        else if (r.attached_voxels == 0) rc.status = CapabilityStatus::Invalid;
        else if (r.attached_voxels < rest_att || r.bond_condition < 1.0 - 1e-9) rc.status = CapabilityStatus::Degraded;
        snap.regions.push_back(std::move(rc));
    }
    for (std::uint32_t v = 0; v < body.voxel_count(); ++v) {
        if (!runtime.voxel_attached(v)) continue;
        const double m = body.voxel_mass(v);
        snap.attached_mass += m;
        snap.center_of_mass += body.voxel_center(v) * m;
    }
    if (snap.attached_mass > 0.0) snap.center_of_mass = snap.center_of_mass / snap.attached_mass;

    // ---- joints -------------------------------------------------------------
    for (std::size_t ai = 0; ai < joints_.size(); ++ai) {
        const JointGeometry& jg = joints_[ai];
        JointCapability jc;
        jc.name = jg.name;
        jc.articulation = static_cast<int>(ai);
        if (jg.across_bonds.empty()) {
            jc.status = CapabilityStatus::Unknown;
            jc.bone_continuity = jc.load_capacity = 0.0;
            jc.distal_attached = false;
            jc.reason = "no bony articulation in the rest anatomy at this resolution";
        } else {
            double live = 0.0;
            for (const auto b : jg.across_bonds) live += bond_weight(b);
            jc.bone_continuity = live / static_cast<double>(jg.across_bonds.size());
            jc.capsular = jg.capsular;
            jc.distal_attached = false;
            for (const auto v : jg.distal_bone)
                if (runtime.voxel_attached(v)) { jc.distal_attached = true; break; }
            if (!jg.distal_bone.empty()) jc.distal_island = runtime.island_of_voxel(jg.distal_bone.front());
            jc.distal_shaft = 1.0;
            if (!jg.shaft_rest.empty()) {
                std::vector<double> lv(jg.shaft_rest.size(), 0.0);
                for (const auto& c : jg.shaft_cross) lv[static_cast<std::size_t>(c.boundary)] += bond_weight(c.bond);
                for (std::size_t k = 0; k < lv.size(); ++k)
                    if (jg.shaft_rest[k] > 0) jc.distal_shaft = std::min(jc.distal_shaft, lv[k] / jg.shaft_rest[k]);
            }
            jc.load_capacity = jc.distal_attached ? std::min(jc.bone_continuity, jc.distal_shaft) : 0.0;
            if (!jc.distal_attached || jc.bone_continuity <= 0.0) {
                jc.status = CapabilityStatus::Invalid;
                jc.reason = "bone continuity across the joint is lost";
            } else if (jc.load_capacity < thresholds_.viable) {
                jc.status = CapabilityStatus::Degraded;
                jc.reason = "bone/joint load path at " + pct(jc.load_capacity);
            }
            if (jc.capsular && jc.reason.empty()) jc.reason = "capsular articulation: no bony contact at this resolution; load path is the spanning tissue";
        }
        snap.joints.push_back(std::move(jc));
    }

    // ---- actuators ------------------------------------------------------------
    std::vector<std::uint8_t> a_seen, b_seen;
    std::vector<std::uint32_t> queue;
    for (const ActuatorGeometry& g : actuators_) {
        ActuatorState st;
        st.name = g.name;
        st.articulation = g.articulation;
        st.dof = g.dof;
        st.direction = g.direction;
        st.nominal_torque = g.nominal_torque;
        st.rest_voxels = g.voxels.size();
        st.shared_cuff = g.shared_cuff;
        st.soft_anchor = g.soft_origin || g.soft_insertion;
        const JointCapability& jc = snap.joints[static_cast<std::size_t>(g.articulation)];
        if (!g.modelled) {
            st.status = CapabilityStatus::Unknown;
            st.f_loadpath = st.f_origin = st.f_insertion = st.f_joint = st.f_integrity = st.capacity = 0.0;
            st.reason = g.unmodelled_reason;
            snap.actuators.push_back(std::move(st));
            continue;
        }
        if (jc.status == CapabilityStatus::Unknown) {
            st.status = CapabilityStatus::Unknown;
            st.capacity = st.f_joint = 0.0;
            st.reason = jc.reason;
            snap.actuators.push_back(std::move(st));
            continue;
        }
        auto flood = [&](const std::vector<std::uint32_t>& seeds, std::vector<std::uint8_t>& seen) {
            seen.assign(g.voxels.size(), 0);
            queue.clear();
            for (const auto s : seeds)
                if (runtime.voxel_attached(g.voxels[s])) { seen[s] = 1; queue.push_back(s); }
            for (std::size_t head = 0; head < queue.size(); ++head)
                for (const auto& e : g.adjacency[queue[head]])
                    if (!seen[e.first] && bond_weight(e.second) > 0.0) { seen[e.first] = 1; queue.push_back(e.first); }
        };
        flood(g.start, a_seen);
        flood(g.end, b_seen);
        for (std::size_t i = 0; i < g.voxels.size(); ++i) st.connected_voxels += a_seen[i] && b_seen[i];
        std::vector<double> live(g.rest_cross.size(), 0.0);
        for (const auto& c : g.crossings)
            if (a_seen[c.a] && b_seen[c.a] && a_seen[c.b] && b_seen[c.b]) live[static_cast<std::size_t>(c.boundary)] += bond_weight(c.bond);
        st.f_loadpath = 1.0;
        for (std::size_t k = 0; k < live.size(); ++k)
            st.f_loadpath = std::min(st.f_loadpath, live[k] / static_cast<double>(g.rest_cross[k]));
        st.f_loadpath = std::clamp(st.f_loadpath, 0.0, 1.0);
        auto anchor = [&](const std::vector<std::uint32_t>& bonds) {
            double w = 0.0;
            for (const auto b : bonds) w += bond_weight(b);
            return w / static_cast<double>(bonds.size());
        };
        st.f_origin = anchor(g.origin_bonds);
        st.f_insertion = anchor(g.insertion_bonds);
        double cond = 0.0;
        for (const auto b : g.internal_bonds) cond += bond_weight(b);
        st.f_integrity = g.internal_bonds.empty() ? 0.0 : cond / static_cast<double>(g.internal_bonds.size());
        st.f_joint = (jc.distal_attached && jc.bone_continuity > 0.0) ? 1.0 : 0.0;
        st.capacity = std::min({st.f_loadpath, st.f_origin, st.f_insertion}) * st.f_joint;
        if (snap.rig_released) st.capacity = 0.0;
        st.available_torque = st.nominal_torque * st.capacity;
        if (snap.rig_released) {
            st.status = CapabilityStatus::Invalid;
            st.reason = "rig released: entity is passive";
        } else if (st.f_joint <= 0.0) {
            st.status = CapabilityStatus::Invalid;
            st.reason = "no bony lever: " + jc.reason;
        } else if (st.capacity < thresholds_.invalid) {
            st.status = CapabilityStatus::Invalid;
            if (st.f_loadpath <= std::min(st.f_origin, st.f_insertion)) st.reason = "muscle/tendon load path severed (" + pct(st.f_loadpath) + ")";
            else if (st.f_origin <= st.f_insertion) st.reason = "origin attachment lost (" + pct(st.f_origin) + ")";
            else st.reason = "insertion attachment lost (" + pct(st.f_insertion) + ")";
        } else if (st.capacity < thresholds_.viable) {
            st.status = CapabilityStatus::Degraded;
            if (st.f_loadpath <= std::min(st.f_origin, st.f_insertion)) st.reason = "load-path cross-section at " + pct(st.f_loadpath);
            else if (st.f_origin <= st.f_insertion) st.reason = "origin attachment at " + pct(st.f_origin);
            else st.reason = "insertion attachment at " + pct(st.f_insertion);
        }
        snap.actuators.push_back(std::move(st));
    }
    for (std::size_t ai = 0; ai < snap.joints.size(); ++ai)
        for (const int d : articulation_dofs_[ai])
            snap.joints[ai].stiffness.push_back(std::min(snap.actuators[static_cast<std::size_t>(d) * 2].capacity,
                                                         snap.actuators[static_cast<std::size_t>(d) * 2 + 1].capacity));

    // ---- chains ------------------------------------------------------------------
    for (const ChainGeometry& cg : chains_) {
        ChainCapability cc;
        cc.name = cg.name;
        cc.type = cg.type;
        const std::size_t total = cg.rest_attached;
        std::size_t attached = 0;
        for (const auto r : cg.contact_regions) attached += runtime.region_states()[r].attached_voxels;
        cc.effector_fraction = total > 0 ? static_cast<double>(attached) / static_cast<double>(total) : 0.0;
        bool unknown = total == 0, lever_lost = false;
        std::size_t modelled = 0, unmodelled = 0;
        std::string weakest;
        for (const int a : cg.articulations) {
            const JointCapability& jc = snap.joints[static_cast<std::size_t>(a)];
            unknown = unknown || jc.status == CapabilityStatus::Unknown;
            lever_lost = lever_lost || jc.status == CapabilityStatus::Invalid;
            if (jc.load_capacity < cc.support_capacity) { cc.support_capacity = jc.load_capacity; weakest = jc.name; }
            for (const int d : articulation_dofs_[static_cast<std::size_t>(a)])
                for (int k = 0; k < 2; ++k) {
                    const ActuatorState& as = snap.actuators[static_cast<std::size_t>(d) * 2 + static_cast<std::size_t>(k)];
                    if (as.status == CapabilityStatus::Unknown) { ++unmodelled; continue; }  // unmodelled actuators do not bound the chain
                    ++modelled;
                    cc.motor_capacity = std::min(cc.motor_capacity, as.capacity);
                }
        }
        cc.reach = (cc.effector_fraction >= thresholds_.effector_minimum && !lever_lost) ? cg.reach : 0.0;
        cc.unmodelled_actuators = unmodelled;
        if (unknown) {
            cc.status = CapabilityStatus::Unknown;
            cc.reason = "chain anatomy is not fully modelled at this resolution";
        } else if (modelled == 0 && unmodelled > 0) {
            // Fail closed: with no modelled actuator the chain has no motor
            // capacity to report, so it must not read as 100 %.
            cc.status = CapabilityStatus::Unknown;
            cc.motor_capacity = 0.0;
            cc.reason = "no actuator modelled at this resolution (" + std::to_string(unmodelled) + " unknown)";
        } else if (snap.rig_released) {
            cc.status = CapabilityStatus::Invalid;
            cc.reason = "rig released: entity is passive";
        } else if (cc.effector_fraction < thresholds_.effector_minimum) {
            cc.status = CapabilityStatus::Invalid;
            cc.reason = "effector " + pct(cc.effector_fraction) + " attached";
        } else if (lever_lost) {
            cc.status = CapabilityStatus::Invalid;
            cc.reason = "skeletal continuity lost at " + weakest;
        } else if (cg.type == "leg" && cc.support_capacity < thresholds_.support_minimum) {
            cc.status = CapabilityStatus::Invalid;
            cc.reason = "load path through " + weakest + " at " + pct(cc.support_capacity);
        } else if (cc.support_capacity < thresholds_.viable || cc.motor_capacity < thresholds_.viable || cc.effector_fraction < 1.0) {
            cc.status = CapabilityStatus::Degraded;
            cc.reason = "support " + pct(cc.support_capacity) + ", weakest actuator " + pct(cc.motor_capacity);
        }
        snap.chains.push_back(std::move(cc));
    }

    // ---- generic actions ------------------------------------------------------------
    {
        std::size_t legs = 0, viable_legs = 0;
        double leg_bound = 1.0;
        CapabilityStatus leg_status = CapabilityStatus::Viable;
        std::string leg_reason;
        bool leg_unknown = false;
        for (const auto& c : snap.chains) {
            if (c.type != "leg") continue;
            ++legs;
            leg_unknown = leg_unknown || c.status == CapabilityStatus::Unknown;
            if (c.status != CapabilityStatus::Invalid && c.status != CapabilityStatus::Unknown) ++viable_legs;
            leg_bound = std::min(leg_bound, c.status == CapabilityStatus::Invalid ? 0.0 : std::min(c.support_capacity, c.motor_capacity));
            if (c.status != CapabilityStatus::Viable) {
                leg_status = worst(leg_status, c.status);
                leg_reason += (leg_reason.empty() ? "" : "; ") + c.name + ": " + c.reason;
            }
        }
        ActionAssessment stand{"stand", CapabilityStatus::Viable, 1.0, ""};
        ActionAssessment walk{"walk", CapabilityStatus::Viable, 1.0, ""};
        if (legs < 2) {
            stand.status = walk.status = CapabilityStatus::Unknown;
            stand.bound = walk.bound = 0.0;
            stand.reason = walk.reason = "schema defines fewer than two leg chains";
        } else if (leg_unknown) {
            stand.status = walk.status = CapabilityStatus::Unknown;
            stand.bound = walk.bound = 0.0;
            stand.reason = walk.reason = leg_reason;
        } else {
            stand.status = viable_legs >= 2 ? leg_status : CapabilityStatus::Invalid;
            walk.status = viable_legs == legs ? leg_status : CapabilityStatus::Invalid;
            stand.bound = viable_legs >= 2 ? leg_bound : 0.0;
            walk.bound = viable_legs == legs ? leg_bound : 0.0;
            stand.reason = walk.reason = leg_reason;
        }
        snap.actions.push_back(stand);
        snap.actions.push_back(walk);
        for (const auto& c : snap.chains) {
            ActionAssessment a;
            a.action = (c.type == "arm" ? "reach:" : "support:") + c.name;
            a.status = c.status;
            a.bound = c.status == CapabilityStatus::Invalid || c.status == CapabilityStatus::Unknown
                ? 0.0 : (c.type == "arm" ? c.motor_capacity : c.support_capacity);
            a.reason = c.reason;
            snap.actions.push_back(std::move(a));
        }
    }
    snap.complete = snap.regions.size() == runtime.region_states().size() && snap.actuators.size() == actuators_.size()
        && snap.joints.size() == joints_.size() && snap.chains.size() == chains_.size();
    return snap;
}

} // namespace sarx
