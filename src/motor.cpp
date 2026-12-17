#include "sarx/motor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sarx {
namespace {

JointTransform to_transform(const Rotation& q, const Vec3& t) {
    JointTransform x;
    const Vec3 c0 = rotate(q, {1, 0, 0}), c1 = rotate(q, {0, 1, 0}), c2 = rotate(q, {0, 0, 1});
    x.m = {c0.x, c0.y, c0.z, c1.x, c1.y, c1.z, c2.x, c2.y, c2.z};
    x.t = t;
    return x;
}

// Rotation angle of q about `axis` (swing-twist decomposition).
double twist_angle(const Rotation& q, const Vec3& axis) {
    double a = 2.0 * std::atan2(q.x * axis.x + q.y * axis.y + q.z * axis.z, q.w);
    const double pi = 3.14159265358979323846;
    while (a > pi) a -= 2.0 * pi;
    while (a < -pi) a += 2.0 * pi;
    return a;
}

} // namespace

MotorSkeleton::MotorSkeleton(const BoundAnatomy& bound, const CapabilityModel& model, const AnatomicalRuntime& rest, MotorConfig config)
    : config_(config) {
    const std::size_t nj = bound.joint_parent.size();
    joint_parent_ = bound.joint_parent;
    joint_pivot_.assign(nj, Vec3{});
    joint_dofs_.resize(nj);
    for (std::size_t j = 0; j < nj; ++j)
        if (bound.desc.joint_names[j] == bound.schema.root_joint) root_joint_ = static_cast<int>(j);
    for (const auto& ref : model.dofs()) {
        const BoundArticulation& art = bound.articulations[static_cast<std::size_t>(ref.articulation)];
        const BoundDof& bd = art.dofs[static_cast<std::size_t>(ref.local)];
        Dof d;
        d.name = bd.name;
        d.joint = art.joint;
        d.axis = normalized(bd.axis);
        d.min_angle = bd.min_angle;
        d.max_angle = bd.max_angle;
        joint_pivot_[static_cast<std::size_t>(art.joint)] = art.pivot;
        joint_dofs_[static_cast<std::size_t>(art.joint)].push_back(static_cast<int>(dofs_.size()));
        dofs_.push_back(std::move(d));
    }
    state_.assign(dofs_.size(), {});
    dof_subtree_.resize(dofs_.size());
    for (std::size_t d = 0; d < dofs_.size(); ++d)
        for (std::size_t j = 0; j < nj; ++j)
            if (static_cast<int>(j) == dofs_[d].joint || bound.joint_is_descendant(static_cast<int>(j), dofs_[d].joint))
                dof_subtree_[d].push_back(static_cast<int>(j));
    const double ground = config_.ground_height;
    for (std::size_t c = 0; c < bound.chains.size(); ++c) {
        const BoundChain& bc = bound.chains[c];
        Chain ch;
        ch.name = bc.name;
        ch.type = bc.type;
        ch.side = bc.side;
        ch.effector_joint = bc.effector_joint;
        ch.effector_rest = bc.effector_rest;
        ch.contact_rest = bc.type == "leg" ? Vec3{bc.effector_rest.x, ground, bc.effector_rest.z} : bc.effector_rest;
        const BoundArticulation& first = bound.articulations[static_cast<std::size_t>(bc.articulations.front())];
        ch.base_joint = first.joint;
        ch.base_rest = first.pivot;
        for (const int a : bc.articulations)
            for (std::size_t d = 0; d < dofs_.size(); ++d)
                if (dofs_[d].joint == bound.articulations[static_cast<std::size_t>(a)].joint) {
                    ch.dofs.push_back(static_cast<int>(d));
                    dofs_[d].chain = static_cast<int>(c);
                }
        chains_.push_back(std::move(ch));
    }
    // Root handle: the midpoint of the leg chain bases (hip centre). Yaw is
    // applied about the vertical through this point.
    {
        Vec3 sum{};
        int n = 0;
        for (const auto& ch : chains_)
            if (ch.type == "leg") { sum += ch.base_rest; ++n; }
        root_rest_ = n > 0 ? sum / static_cast<double>(n) : Vec3{};
    }
    root_.position = root_rest_;
    segment_mass_.assign(nj, 0.0);
    segment_com_.assign(nj, Vec3{});
    set_capability(model.evaluate(rest), rest);
}

int MotorSkeleton::find_dof(const std::string& name) const {
    for (std::size_t i = 0; i < dofs_.size(); ++i)
        if (dofs_[i].name == name) return static_cast<int>(i);
    return -1;
}

std::vector<double> MotorSkeleton::angles() const {
    std::vector<double> a(state_.size());
    for (std::size_t i = 0; i < a.size(); ++i) a[i] = state_[i].angle;
    return a;
}

void MotorSkeleton::set_capability(const CapabilitySnapshot& snap, const AnatomicalRuntime& runtime) {
    for (std::size_t d = 0; d < dofs_.size(); ++d) {
        MotorDofState& s = state_[d];
        s.limit_positive = snap.torque_limit(static_cast<int>(d), +1);
        s.limit_negative = snap.torque_limit(static_cast<int>(d), -1);
        const std::size_t a = d * 2;
        const bool have = snap.complete && a + 1 < snap.actuators.size();
        s.passive = have && snap.actuators[a].status == CapabilityStatus::Unknown
            && snap.actuators[a + 1].status == CapabilityStatus::Unknown;
        s.flail = false;
        if (have) {
            const auto& jc = snap.joints[static_cast<std::size_t>(snap.actuators[a].articulation)];
            s.flail = jc.status == CapabilityStatus::Invalid;
        }
    }
    const AnatomyBody& body = runtime.body();
    std::fill(segment_mass_.begin(), segment_mass_.end(), 0.0);
    std::fill(segment_com_.begin(), segment_com_.end(), Vec3{});
    total_mass_ = 0.0;
    for (std::uint32_t v = 0; v < body.voxel_count(); ++v) {
        if (!runtime.voxel_attached(v)) continue;
        const std::size_t j = body.voxel_primary_joint(v);
        if (j >= segment_mass_.size()) continue;
        const double m = body.voxel_mass(v);
        segment_mass_[j] += m;
        segment_com_[j] += body.voxel_rest_center(v) * m;
        total_mass_ += m;
    }
    for (std::size_t j = 0; j < segment_mass_.size(); ++j)
        if (segment_mass_[j] > 0.0) segment_com_[j] = segment_com_[j] / segment_mass_[j];
    // Rest-configuration inertia of the attached distal mass about each DOF.
    for (std::size_t d = 0; d < dofs_.size(); ++d) {
        const Vec3 pivot = joint_pivot_[static_cast<std::size_t>(dofs_[d].joint)];
        double inertia = 0.0;
        for (const int j : dof_subtree_[d]) {
            const Vec3 r = segment_com_[static_cast<std::size_t>(j)] - pivot;
            const Vec3 perp = r - dofs_[d].axis * dot(r, dofs_[d].axis);
            inertia += segment_mass_[static_cast<std::size_t>(j)] * (length_squared(perp) + 0.0015);
        }
        state_[d].inertia = std::max(config_.min_inertia, inertia);
    }
}

void MotorSkeleton::set_target(int dof, double angle) {
    if (dof < 0 || dof >= static_cast<int>(dofs_.size())) return;
    const Dof& d = dofs_[static_cast<std::size_t>(dof)];
    state_[static_cast<std::size_t>(dof)].target = std::clamp(angle, d.min_angle, d.max_angle);
}

void MotorSkeleton::set_payload(int chain, double mass_kg) {
    if (chain >= 0 && chain < static_cast<int>(chains_.size())) chains_[static_cast<std::size_t>(chain)].payload = std::max(0.0, mass_kg);
}

void MotorSkeleton::snap(const std::vector<double>& a) {
    for (std::size_t d = 0; d < dofs_.size() && d < a.size(); ++d) {
        state_[d].angle = state_[d].target = std::clamp(a[d], dofs_[d].min_angle, dofs_[d].max_angle);
        state_[d].velocity = 0.0;
    }
}

void MotorSkeleton::forward(const std::vector<double>& angles, const MotorRoot& root, Pose& pose) const {
    const std::size_t nj = joint_parent_.size();
    pose.q.resize(nj);
    pose.t.resize(nj);
    pose.pre.resize(dofs_.size());
    const Rotation base_q = axis_angle({0, 1, 0}, root.yaw);
    const Vec3 base_t = root.position - rotate(base_q, root_rest_);
    for (std::size_t j = 0; j < nj; ++j) {
        const int p = joint_parent_[j];
        const Rotation qp = p >= 0 ? pose.q[static_cast<std::size_t>(p)] : base_q;
        const Vec3 tp = p >= 0 ? pose.t[static_cast<std::size_t>(p)] : base_t;
        if (joint_dofs_[j].empty()) {
            pose.q[j] = qp;
            pose.t[j] = tp;
            continue;
        }
        Rotation dq{};
        for (const int d : joint_dofs_[j]) {
            pose.pre[static_cast<std::size_t>(d)] = normalized(qp * dq);
            dq = dq * axis_angle(dofs_[static_cast<std::size_t>(d)].axis, angles[static_cast<std::size_t>(d)]);
        }
        const Vec3 pivot = joint_pivot_[j];
        pose.q[j] = normalized(qp * dq);
        pose.t[j] = rotate(qp, pivot - rotate(dq, pivot)) + tp;
    }
}

std::vector<JointTransform> MotorSkeleton::joint_transforms(const std::vector<double>& angles, const MotorRoot& root) const {
    Pose pose;
    forward(angles, root, pose);
    std::vector<JointTransform> out(pose.q.size());
    for (std::size_t j = 0; j < out.size(); ++j) out[j] = to_transform(pose.q[j], pose.t[j]);
    return out;
}

Vec3 MotorSkeleton::effector(int chain, const std::vector<double>& angles, const MotorRoot& root) const {
    forward(angles, root, scratch_);
    const Chain& c = chains_[static_cast<std::size_t>(chain)];
    const auto j = static_cast<std::size_t>(c.effector_joint);
    return rotate(scratch_.q[j], c.effector_rest) + scratch_.t[j];
}

Vec3 MotorSkeleton::contact(int chain, const std::vector<double>& angles, const MotorRoot& root) const {
    forward(angles, root, scratch_);
    const Chain& c = chains_[static_cast<std::size_t>(chain)];
    const auto j = static_cast<std::size_t>(c.effector_joint);
    return rotate(scratch_.q[j], c.contact_rest) + scratch_.t[j];
}

Vec3 MotorSkeleton::chain_base(int chain, const std::vector<double>& angles, const MotorRoot& root) const {
    forward(angles, root, scratch_);
    const Chain& c = chains_[static_cast<std::size_t>(chain)];
    const auto j = static_cast<std::size_t>(c.base_joint);
    return rotate(scratch_.q[j], c.base_rest) + scratch_.t[j];
}

Vec3 MotorSkeleton::center_of_mass(const std::vector<double>& angles, const MotorRoot& root) const {
    forward(angles, root, scratch_);
    Vec3 sum{};
    double mass = 0.0;
    for (std::size_t j = 0; j < segment_mass_.size(); ++j) {
        if (segment_mass_[j] <= 0.0) continue;
        sum += (rotate(scratch_.q[j], segment_com_[j]) + scratch_.t[j]) * segment_mass_[j];
        mass += segment_mass_[j];
    }
    for (const Chain& c : chains_) {
        if (c.payload <= 0.0) continue;
        const auto j = static_cast<std::size_t>(c.effector_joint);
        sum += (rotate(scratch_.q[j], c.effector_rest) + scratch_.t[j]) * c.payload;
        mass += c.payload;
    }
    return mass > 0.0 ? sum / mass : root.position;
}

Vec3 MotorSkeleton::root_for_contact(int chain, const Vec3& planted, const std::vector<double>& angles, double yaw) const {
    MotorRoot zero;
    zero.yaw = yaw;
    zero.position = {};
    return planted - contact(chain, angles, zero);
}

std::vector<double> MotorSkeleton::load_torques(const std::vector<double>& angles, const MotorRoot& root,
                                                const std::vector<MotorSupport>& supports) const {
    Pose pose;
    forward(angles, root, pose);
    std::vector<double> out(dofs_.size(), 0.0);
    double mass = total_mass_;
    for (const Chain& c : chains_) mass += c.payload;
    // Ground reactions: the vertical component carries the weight share; the
    // line of action passes through the centre of mass (no net moment about
    // it), limited to a friction cone.
    std::vector<Vec3> reaction(supports.size());
    if (!supports.empty()) {
        Vec3 com{};
        double m = 0.0;
        for (std::size_t j = 0; j < segment_mass_.size(); ++j) {
            com += (rotate(pose.q[j], segment_com_[j]) + pose.t[j]) * segment_mass_[j];
            m += segment_mass_[j];
        }
        com = m > 0.0 ? com / m : root.position;
        const double g = length(config_.gravity);
        for (std::size_t si = 0; si < supports.size(); ++si) {
            const double vertical = mass * g * supports[si].share;
            Vec3 lean = com - supports[si].point;
            const double rise = std::max(0.2, lean.y);
            Vec3 horizontal{lean.x / rise, 0.0, lean.z / rise};
            const double hl = length(horizontal);
            if (hl > config_.friction) horizontal = horizontal * (config_.friction / hl);
            reaction[si] = Vec3{horizontal.x, 1.0, horizontal.z} * vertical;
        }
    }
    for (std::size_t d = 0; d < dofs_.size(); ++d) {
        const auto j = static_cast<std::size_t>(dofs_[d].joint);
        const Vec3 pivot = rotate(pose.q[j], joint_pivot_[j]) + pose.t[j];
        const Vec3 axis = rotate(pose.pre[d], dofs_[d].axis);
        Vec3 moment{};
        for (const int k : dof_subtree_[d]) {
            const auto ks = static_cast<std::size_t>(k);
            if (segment_mass_[ks] <= 0.0) continue;
            const Vec3 c = rotate(pose.q[ks], segment_com_[ks]) + pose.t[ks];
            moment += cross(c - pivot, config_.gravity * segment_mass_[ks]);
        }
        for (const Chain& c : chains_) {
            if (c.payload <= 0.0) continue;
            if (std::find(dof_subtree_[d].begin(), dof_subtree_[d].end(), c.effector_joint) == dof_subtree_[d].end()) continue;
            const auto e = static_cast<std::size_t>(c.effector_joint);
            moment += cross(rotate(pose.q[e], c.effector_rest) + pose.t[e] - pivot, config_.gravity * c.payload);
        }
        for (std::size_t si = 0; si < supports.size(); ++si) {
            const MotorSupport& s = supports[si];
            if (s.chain != dofs_[d].chain || s.share <= 0.0) continue;
            // Ground reaction on the planted contact, carried up the chain.
            moment += cross(s.point - pivot, reaction[si]);
        }
        out[d] = dot(axis, moment);
    }
    return out;
}

double MotorSkeleton::static_utilisation(int chain, const std::vector<double>& angles, const MotorRoot& root,
                                         const std::vector<MotorSupport>& supports, std::string* limiting) const {
    const std::vector<double> load = load_torques(angles, root, supports);
    double worst = 0.0;
    for (const int d : chains_[static_cast<std::size_t>(chain)].dofs) {
        const MotorDofState& s = state_[static_cast<std::size_t>(d)];
        if (s.passive) continue;
        const double need = std::abs(load[static_cast<std::size_t>(d)]);
        if (need < 0.5) continue;  // N*m: below the passive joint friction scale
        const double limit = s.flail ? 0.0 : (load[static_cast<std::size_t>(d)] < 0.0 ? s.limit_positive : s.limit_negative);
        const double ratio = limit > 1e-9 ? need / limit : std::numeric_limits<double>::infinity();
        if (ratio > worst) {
            worst = ratio;
            if (limiting) *limiting = dofs_[static_cast<std::size_t>(d)].name;
        }
    }
    return worst;
}

MotorSkeleton::IkResult MotorSkeleton::solve_ik(int chain, const Vec3& target_in, const MotorRoot& root, std::vector<double>& angles,
                                                bool use_contact, const IkSettings& settings, const std::vector<int>& frozen) const {
    const Chain& c = chains_[static_cast<std::size_t>(chain)];
    // A flat (ground-conforming) foot keeps the contact point straight below
    // the effector joint, so the contact target maps to an effector target.
    const Vec3 target = use_contact ? target_in - rotate(axis_angle({0, 1, 0}, root.yaw), c.contact_rest - c.effector_rest) : target_in;
    std::vector<int> active;
    for (const int d : c.dofs) {
        const MotorDofState& s = state_[static_cast<std::size_t>(d)];
        if (s.passive || s.flail) continue;
        if (std::find(frozen.begin(), frozen.end(), d) != frozen.end()) continue;
        active.push_back(d);
    }
    IkResult result;
    Pose pose;
    const auto e = static_cast<std::size_t>(c.effector_joint);
    for (int it = 0;; ++it) {
        forward(angles, root, pose);
        const Vec3 p = rotate(pose.q[e], c.effector_rest) + pose.t[e];
        const Vec3 err = target - p;
        result.error = length(err);
        result.iterations = it;
        if (result.error <= settings.tolerance) { result.converged = true; break; }
        if (it >= settings.max_iterations || active.empty()) break;
        std::vector<Vec3> cols(active.size());
        double a[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
        for (std::size_t i = 0; i < active.size(); ++i) {
            const auto d = static_cast<std::size_t>(active[i]);
            const auto j = static_cast<std::size_t>(dofs_[d].joint);
            const Vec3 pivot = rotate(pose.q[j], joint_pivot_[j]) + pose.t[j];
            cols[i] = cross(rotate(pose.pre[d], dofs_[d].axis), p - pivot);
            const double v[3] = {cols[i].x, cols[i].y, cols[i].z};
            for (int r = 0; r < 3; ++r)
                for (int s = 0; s < 3; ++s) a[r][s] += v[r] * v[s];
        }
        const double lambda2 = settings.damping * settings.damping;
        for (int r = 0; r < 3; ++r) a[r][r] += lambda2;
        // Solve (J J^T + lambda^2 I) y = err by Cramer's rule.
        const double det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
        if (std::abs(det) < 1e-18) break;
        const double b[3] = {err.x, err.y, err.z};
        double y[3];
        for (int col = 0; col < 3; ++col) {
            double m[3][3];
            for (int r = 0; r < 3; ++r)
                for (int s = 0; s < 3; ++s) m[r][s] = s == col ? b[r] : a[r][s];
            y[col] = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])) / det;
        }
        const Vec3 yv{y[0], y[1], y[2]};
        for (std::size_t i = 0; i < active.size(); ++i) {
            const auto d = static_cast<std::size_t>(active[i]);
            const double step = std::clamp(dot(cols[i], yv), -settings.max_step, settings.max_step);
            angles[d] = std::clamp(angles[d] + step, dofs_[d].min_angle, dofs_[d].max_angle);
        }
    }
    return result;
}

void MotorSkeleton::integrate(double h) {
    const std::vector<double> theta = angles();
    const std::vector<double> load = load_torques(theta, root_, supports_);
    Pose pose;
    forward(theta, root_, pose);
    double mass = total_mass_;
    for (const Chain& c : chains_) mass += c.payload;
    const Rotation yaw_q = axis_angle({0, 1, 0}, root_.yaw);
    for (std::size_t d = 0; d < dofs_.size(); ++d) {
        MotorDofState& s = state_[d];
        const Dof& dof = dofs_[d];
        s.load = load[d];
        double share = 0.0;
        Vec3 planted{};
        for (const MotorSupport& sup : supports_)
            if (sup.chain == dof.chain && sup.share > 0.0) { share = sup.share; planted = sup.point; }
        if (s.passive && !s.flail) {
            // No motor: conform to the ground under load, else go neutral.
            double goal = s.target;
            if (share > 0.0) goal = std::clamp(s.angle + twist_angle(conjugate(pose.q[static_cast<std::size_t>(dof.joint)]) * yaw_q, dof.axis), dof.min_angle, dof.max_angle);
            const double step = std::clamp(goal - s.angle, -config_.passive_rate * h, config_.passive_rate * h);
            s.angle += step;
            s.velocity = step / h;
            s.torque = s.demand = 0.0;
            s.saturated = false;
            continue;
        }
        double inertia = s.inertia;
        if (share > 0.0) {
            const auto j = static_cast<std::size_t>(dof.joint);
            const Vec3 pivot = rotate(pose.q[j], joint_pivot_[j]) + pose.t[j];
            inertia += share * mass * 0.25 * length_squared(planted - pivot);
        }
        const double wn = config_.natural_frequency;
        const double kp = inertia * wn * wn, kd = 2.0 * config_.damping_ratio * inertia * wn;
        if (s.flail) {
            s.demand = s.torque = 0.0;
            s.saturated = false;
        } else {
            s.demand = kp * (s.target - s.angle) - kd * s.velocity - s.load;
            s.torque = std::clamp(s.demand, -s.limit_negative, s.limit_positive);
            s.saturated = s.torque != s.demand;
        }
        const double viscous = (s.flail ? 0.5 : config_.viscous) * 2.0 * inertia * wn;
        // Semi-implicit in the damping term (unconditionally stable for it).
        const double accel_explicit = (s.torque + s.load) / inertia;
        s.velocity = (s.velocity + accel_explicit * h) / (1.0 + viscous / inertia * h);
        s.angle += s.velocity * h;
        if (s.angle < dof.min_angle) { s.angle = dof.min_angle; s.velocity = std::max(0.0, s.velocity); }
        if (s.angle > dof.max_angle) { s.angle = dof.max_angle; s.velocity = std::min(0.0, s.velocity); }
    }
    // Root from the planted contacts and the realised angles.
    double total = 0.0;
    Vec3 sum{};
    const std::vector<double> now = angles();
    for (const MotorSupport& sup : supports_) {
        if (sup.share <= 0.0) continue;
        sum += root_for_contact(sup.chain, sup.point, now, root_.yaw) * sup.share;
        total += sup.share;
    }
    if (total > 0.0) root_.position = sum / total;
}

void MotorSkeleton::step(double dt) {
    const int n = std::max(1, static_cast<int>(std::ceil(dt / config_.substep - 1e-9)));
    for (int i = 0; i < n; ++i) integrate(dt / n);
}

} // namespace sarx

namespace sarx {
void MotorSkeleton::relax() {
    for (auto& s : state_) s.torque = s.demand = s.velocity = 0.0;
}
} // namespace sarx
