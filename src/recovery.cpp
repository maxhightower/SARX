// SARX-4R6: autonomous fall recovery (fall -> settle -> assess -> plan -> recover).
//
// After a fall the whole rig is passive (AnatomyBody::release_rig). Once the
// main body has settled the controller assesses whether a get-up is possible
// with what is left of the body:
//   * both legs anatomically present with motor capability (not Invalid or
//     Unknown -- Unknown fails closed);
//   * a squat that both knees/hips can hold within the commit margin
//     (static torque utilisation with the body weight shared on both feet).
// If not, it stays down and says why. Otherwise it re-acquires the rig
// (detached branches excluded, wound voxels stay simulated, each re-driven
// voxel blends from where physics left it) and plays
//   gather: measured lying pose -> squat, blended joint-locally about each
//           pivot so the skeleton stays connected; the pelvis turns upright
//           along the shortest arc (prone gets up over the knees, supine
//           sits up); the pose is kept on the ground plane and its centre of
//           mass horizontal is held where the body lay;
//   rise:   feet fixed, root rises from the squat to standing height with
//           leg IK, arms return to neutral;
// then hands over to Stand. The get-up is a kinematic plan gated by static
// torque feasibility -- the same fidelity as the gait -- not a dynamic
// simulation of pushing off the ground.

#include "sarx/adaptive_controller.hpp"
#include "sarx/rig_asset.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace sarx {
namespace {

double smooth(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

std::string fmt(const char* f, double a) {
    char b[160];
    std::snprintf(b, sizeof b, f, a);
    return b;
}

Vec3 flat(Vec3 v) {
    v.y = 0.0;
    return v;
}

// Rigid inverse (rotation part only; the residual scale of a measured frame is dropped).
JointTransform rigid_inverse(const JointTransform& a) {
    const Rotation r = conjugate(affine_rotation(a));
    JointTransform out = affine_from_trs({}, r, {1, 1, 1});
    out.t = rotate(r, a.t) * -1.0;
    return out;
}

JointTransform rigid(const JointTransform& a) {
    JointTransform out = affine_from_trs({}, affine_rotation(a), {1, 1, 1});
    out.t = a.t;
    return out;
}

// Rotation about pivot c followed by a displacement d of the pivot.
JointTransform about_pivot(const Rotation& r, const Vec3& c, const Vec3& d) {
    JointTransform out = affine_from_trs({}, r, {1, 1, 1});
    out.t = c + d - rotate(r, c);
    return out;
}

} // namespace

// Leg IK that also keeps the foot level: the ankle pitch DOF (the last leg
// DOF about a mostly lateral axis) is chosen so the foot's forward axis stays
// horizontal, then the remaining DOFs re-place the contact point.
bool AdaptiveController::level_foot_ik(int c, const Vec3& foot, const MotorRoot& root, std::vector<double>& a, double* tilt_out) const {
    const MotorSkeleton::IkSettings ik{64, config_.leg_ik.tolerance, config_.leg_ik.damping, config_.leg_ik.max_step};
    bool ok = motor_.solve_ik(c, foot, root, a, true, ik, {twist_dof(c)}).converged;
    int ankle = -1;
    for (const int d : motor_.chain_dofs(c))
        if (std::abs(motor_.dof_axis(d).x) > 0.7) ankle = d;
    const int ej = motor_.chain_effector_joint(c);
    if (tilt_out) *tilt_out = 0.0;
    if (ankle < 0 || ej < 0) return ok;
    const Vec3 fwd = bound_->schema.forward;
    for (int pass = 0; pass < 3; ++pass) {
        double best = 1e9, best_angle = a[static_cast<std::size_t>(ankle)];
        const double lo = motor_.dof_min(ankle), hi = motor_.dof_max(ankle);
        for (int k = 0; k <= 60; ++k) {
            std::vector<double> t = a;
            t[static_cast<std::size_t>(ankle)] = lo + (hi - lo) * k / 60.0;
            const JointTransform jt = motor_.joint_transforms(t, root)[static_cast<std::size_t>(ej)];
            const double tilt = std::abs(rotate(affine_rotation(jt), fwd).y);
            if (tilt < best) { best = tilt; best_angle = t[static_cast<std::size_t>(ankle)]; }
        }
        a[static_cast<std::size_t>(ankle)] = best_angle;
        ok = motor_.solve_ik(c, foot, root, a, true, ik, {twist_dof(c), ankle}).converged;
    }
    if (tilt_out) {
        const JointTransform jt = motor_.joint_transforms(a, root)[static_cast<std::size_t>(ej)];
        *tilt_out = std::asin(std::clamp(std::abs(rotate(affine_rotation(jt), fwd).y), 0.0, 1.0));
    }
    return ok;
}

void AdaptiveController::knockdown(const std::string& reason, const Vec3& dv) {
    fall(reason);
    // Velocity change grows linearly with height above the ground (zero at the
    // feet, `dv` at the top of the body): a shove that topples about the feet.
    AnatomyBody& body = runtime_->body_mut();
    const double ground = runtime_->config().step.ground_height;
    double top = ground;
    for (std::uint32_t v = 0; v < body.voxel_count(); ++v)
        if (body.voxel_alive(v)) top = std::max(top, body.voxel_center(v).y);
    const double h = std::max(1e-6, top - ground);
    for (std::uint32_t v = 0; v < body.voxel_count(); ++v)
        if (body.voxel_alive(v)) body.apply_voxel_impulse(v, dv * (body.voxel_mass(v) * std::clamp((body.voxel_center(v).y - ground) / h, 0.0, 1.0)));
}

void AdaptiveController::update_down(double dt) {
    if (!config_.recover || recovery_decided_) return;
    down_time_ += dt;
    const double speed = runtime_->body_mut().largest_component_max_speed();
    settled_time_ = speed < config_.settle_speed ? settled_time_ + dt : 0.0;
    if (settled_time_ < config_.settle_hold) {
        if (down_time_ + config_.fall_settle_time > config_.settle_timeout) {
            recovery_decided_ = true;
            recovery_outcome_ = "stays down: the body did not settle" + fmt(" (fastest voxel %.2f m/s)", speed);
            log("recovery", recovery_outcome_);
        }
        return;
    }
    recovery_decided_ = true;
    std::string why;
    if (!assess_recovery(why)) {
        recovery_outcome_ = "stays down: " + why;
        log("recovery", recovery_outcome_);
        return;
    }
    // Re-acquire the rig from the measured pose, already fitted to the ground.
    runtime_->reacquire_rig(gather_pose(0.0), config_.reacquire_blend);
    if (runtime_->body().rig_released()) {
        recovery_outcome_ = "stays down: no root component to re-acquire";
        log("recovery", recovery_outcome_);
        return;
    }
    // Ground/COM fit of the measured pose itself: phased in over the gather
    // so the first re-driven frame matches where the body lies.
    (void)ground_fit(gather_pose(0.0), &rec_.shift0);
    rec_.shift0.y = 0.0;  // the vertical fit applies from the first frame; only the horizontal COM move is phased in
    {
        std::vector<JointTransform> p0 = ground_fit(gather_pose(0.0), nullptr);
        for (auto& t : p0) t.t -= rec_.shift0;
        runtime_->set_pose(p0);
        runtime_->body_mut().set_pose(p0);
        runtime_->body_mut().rebase_reacquire_blend(config_.reacquire_blend);
    }
    rec_.phase = 1;
    rec_.t = 0.0;
    recovery_outcome_ = "recovering";
    log("recovery", why);
    set_mode(ControlMode::Recovering, "getting up");
}

bool AdaptiveController::assess_recovery(std::string& why) {
    // Capability of what is left (evaluated on the released body: the
    // anatomy, not the rig authority, decides).
    snapshot_ = model_.evaluate(*runtime_, true);
    motor_.set_capability(snapshot_, *runtime_);
    for (const int c : legs_) {
        const ChainCapability& cc = snapshot_.chains[static_cast<std::size_t>(c)];
        if (cc.status == CapabilityStatus::Invalid || cc.status == CapabilityStatus::Unknown) {
            why = motor_.chain_name(c) + " cannot bear weight (" + capability_status_name(cc.status) + (cc.reason.empty() ? "" : ": " + cc.reason) + ")";
            return false;
        }
    }
    if (legs_.size() < 2) { why = "fewer than two legs"; return false; }

    // Measured pose: each joint's bone frame on the main body; a joint with no
    // measurable bone follows its parent rigidly.
    const AnatomyBody& body = runtime_->body();
    const std::size_t nj = body.joint_count();
    joint_order_.clear();
    {
        std::vector<int> depth(nj, -1);
        for (std::size_t j = 0; j < nj; ++j) {
            int d = 0;
            for (int p = body.joint_parent(j); p >= 0 && d < static_cast<int>(nj); p = body.joint_parent(static_cast<std::size_t>(p))) ++d;
            depth[j] = d;
        }
        for (std::size_t j = 0; j < nj; ++j) joint_order_.push_back(static_cast<int>(j));
        std::stable_sort(joint_order_.begin(), joint_order_.end(), [&](int a, int b) { return depth[static_cast<std::size_t>(a)] < depth[static_cast<std::size_t>(b)]; });
    }
    rec_.start.assign(nj, JointTransform{});
    std::vector<char> have(nj, 0);
    std::vector<JointTransform> measured(nj);
    int shallowest = -1;  // first measured joint in hierarchy order
    for (const int j : joint_order_) {
        JointTransform t;
        if (runtime_->measured_joint_transform(static_cast<std::uint16_t>(j), t)) {
            measured[static_cast<std::size_t>(j)] = rigid(t);
            have[static_cast<std::size_t>(j)] = 1;
            if (shallowest < 0) shallowest = j;
        }
    }
    if (shallowest < 0) { why = "no measurable bone on the main body"; return false; }
    // A joint without a bone of its own (e.g. a skeleton root at the pelvis
    // with the bone welded into a child) moves rigidly with its nearest
    // measured relative: its parent if any, else the shallowest measured joint.
    for (const int j : joint_order_) {
        const auto jj = static_cast<std::size_t>(j);
        const int p = body.joint_parent(jj);
        rec_.start[jj] = have[jj] ? measured[jj] : p >= 0 ? rec_.start[static_cast<std::size_t>(p)] : measured[static_cast<std::size_t>(shallowest)];
    }
    int root_joint = -1;
    for (const int j : joint_order_)
        if (body.joint_parent(static_cast<std::size_t>(j)) < 0) { root_joint = j; break; }
    if (root_joint < 0) { why = "no skeleton root"; return false; }

    // Heading after getting up: prone faces where the head points, supine
    // where the feet point, upright keeps its facing.
    const Rotation r0 = affine_rotation(rec_.start[static_cast<std::size_t>(root_joint)]);
    const Vec3 f = rotate(r0, bound_->schema.forward), u = rotate(r0, Vec3{0, 1, 0});
    Vec3 h = flat(f) - flat(u) * f.y;
    if (length(h) < 1e-6) h = flat(f);
    if (length(h) < 1e-6) h = bound_->schema.forward;
    const Vec3 fw = flat(bound_->schema.forward);
    rec_.yaw = std::atan2(cross(fw, h).y, dot(fw, h));
    {
        // Measured centre of mass of the main body.
        double m = 0.0;
        Vec3 sum{};
        for (const auto& isl : runtime_->islands())
            if (isl.mass > m) { m = isl.mass; sum = isl.center_of_mass; }
        rec_.com = sum;
    }

    // Deepest squat both legs can hold; with a weakened leg, also try
    // favouring the stronger one (root shifted toward it so the static load
    // split matches the posture).
    int weak = legs_[0], strong = legs_[1];
    auto ext_cap = [&](int c) { return snapshot_.chains[static_cast<std::size_t>(c)].motor_capacity; };
    if (ext_cap(legs_[1]) < ext_cap(legs_[0])) std::swap(weak, strong);
    std::string limiting, last;
    for (const double frac : config_.squat_depths) {
        for (const double weak_share : config_.recover_weak_shares) {
            const double depth = frac * leg_length_;
            const Rotation yq = axis_angle({0, 1, 0}, rec_.yaw);
            MotorRoot root;
            root.yaw = rec_.yaw;
            root.position = Vec3{0.0, motor_.root_rest().y - depth, 0.0};
            Vec3 feet[2];
            for (int k = 0; k < 2; ++k) {
                const int c = legs_[static_cast<std::size_t>(k)];
                feet[k] = root.position + rotate(yq, flat(motor_.contact_rest(c) - motor_.root_rest()));
                feet[k].y = motor_.contact_rest(c).y;
            }
            const Vec3 fw = legs_[0] == weak ? feet[0] : feet[1], fs = legs_[0] == weak ? feet[1] : feet[0];
            root.position += flat(fs - fw) * (0.5 - weak_share);
            std::vector<double> a = neutral_;
            bool solved = true, flat = true;
            std::vector<MotorSupport> sup;
            for (int k = 0; k < 2; ++k) {
                const int c = legs_[static_cast<std::size_t>(k)];
                double tilt = 0.0;
                solved = level_foot_ik(c, feet[k], root, a, &tilt) && solved;
                if (tilt > config_.max_foot_tilt) { solved = false; flat = false; }
                sup.push_back({c, feet[k], c == weak ? weak_share : 1.0 - weak_share});
            }
            // Arms reach forward at shoulder height (counterbalance; keeps the
            // hands off the ground in the squat).
            for (const int c : arms_) {
                const double reach = snapshot_.chains[static_cast<std::size_t>(c)].reach;
                if (reach <= 0.0) continue;
                const Vec3 shoulder = motor_.chain_base(c, a, root);
                (void)motor_.solve_ik(c, shoulder + rotate(yq, bound_->schema.forward) * (0.8 * reach), root, a, false, config_.arm_ik, {});
            }
            double worst = 0.0;
            for (const int c : legs_) {
                std::string lim;
                const double w = motor_.static_utilisation(c, a, root, sup, &lim);
                if (std::getenv("SARX_REC_DEBUG")) std::fprintf(stderr, "squat %.2f weak share %.2f leg %s util %.2f (%s) solved %d\n", depth, weak_share, motor_.chain_name(c).c_str(), w, lim.c_str(), solved ? 1 : 0);
                if (w > worst) { worst = w; limiting = lim; }
            }
            if (solved && worst <= 1.0 / config_.commit_margin) {
                rec_.squat_angles = a;
                rec_.squat_root = root;
                rec_.squat = motor_.joint_transforms(a, root);
                rec_.depth = depth;
                why = "assessed: " + std::string(f.y < -0.5 ? "prone" : f.y > 0.5 ? "supine" : "on its side") + fmt(", squat %.2f m", depth)
                    + (weak_share < 0.5 ? fmt(" favouring the stronger leg (weaker carries %.0f%%)", 100.0 * weak_share) : std::string())
                    + fmt(", needs %.0f%% of the leg budget", 100.0 * worst);
                return true;
            }
            last = solved ? limiting + (std::isfinite(worst) ? fmt(" needs %.0f%% of its budget", 100.0 * worst) : std::string(" has no torque in the needed direction"))
                          : std::string(flat ? "squat not reachable" : "ankles cannot keep the feet flat in the squat");
        }
    }
    why = "cannot rise from a squat: " + last;
    return false;
}

std::vector<JointTransform> AdaptiveController::gather_pose(double u) const {
    const AnatomyBody& body = runtime_->body();
    const std::size_t nj = rec_.start.size();
    std::vector<JointTransform> out(nj);
    const double s = smooth(u);
    for (const int j : joint_order_) {
        const auto jj = static_cast<std::size_t>(j);
        const int p = body.joint_parent(jj);
        const Vec3 c = body.joint_rest_position(jj);
        JointTransform la = rec_.start[jj], lb = rec_.squat[jj];
        if (p >= 0) {
            la = compose(rigid_inverse(rec_.start[static_cast<std::size_t>(p)]), la);
            lb = compose(rigid_inverse(rec_.squat[static_cast<std::size_t>(p)]), lb);
        }
        const Rotation r = slerp(affine_rotation(la), affine_rotation(lb), s);
        const Vec3 da = la.apply(c) - c, db = lb.apply(c) - c;
        const JointTransform local = about_pivot(r, c, da + (db - da) * s);
        out[jj] = p >= 0 ? compose(out[static_cast<std::size_t>(p)], local) : local;
    }
    return out;
}

std::vector<JointTransform> AdaptiveController::ground_fit(std::vector<JointTransform> pose, Vec3* shift_out) {
    AnatomyBody& body = runtime_->body_mut();
    const bool released = body.rig_released();
    Vec3 shift{};
    if (!released) {
        body.set_pose(pose);
        const Vec3 com = body.rig_target_center_of_mass();
        shift = Vec3{rec_.com.x - com.x, runtime_->config().step.ground_height - body.min_rig_target_y(), rec_.com.z - com.z};
    } else {
        // Before re-acquisition the rig targets are not maintained: evaluate
        // on the measured pose through the motor-free path (no shift needed
        // beyond keeping the body above the ground; the blend absorbs the rest).
        shift = Vec3{};
    }
    for (auto& t : pose) t.t += shift;
    if (shift_out) *shift_out = shift;
    return pose;
}

void AdaptiveController::update_recovery(double dt) {
    rec_.t += dt;
    if (rec_.phase == 1) {
        const double u = std::min(1.0, rec_.t / config_.gather_time);
        Vec3 shift{};
        std::vector<JointTransform> pose = ground_fit(gather_pose(u), &shift);
        const Vec3 undo = rec_.shift0 * -(1.0 - smooth(u));
        for (auto& t : pose) t.t += undo;
        shift += undo;
        runtime_->set_pose(pose);
        if (u >= 1.0) {
            rec_.shift = shift;
            rec_.feet.clear();
            MotorRoot r = rec_.squat_root;
            r.position += shift;
            for (const int c : legs_) rec_.feet.push_back(motor_.contact(c, rec_.squat_angles, r));
            rec_.squat_root = r;
            rec_.phase = 2;
            rec_.t = 0.0;
            if (std::getenv("SARX_REC_DEBUG")) {
                std::fprintf(stderr, "gather end shift (%.3f %.3f %.3f) feet", shift.x, shift.y, shift.z);
                for (const Vec3& f : rec_.feet) std::fprintf(stderr, " (%.3f %.3f %.3f)", f.x, f.y, f.z);
                std::fprintf(stderr, " root (%.3f %.3f %.3f) stand_height %.3f\n", r.position.x, r.position.y, r.position.z, stand_height_);
                const AnatomyBody& b = runtime_->body();
                std::vector<std::pair<double, std::uint32_t>> low;
                for (std::uint32_t v = 0; v < b.voxel_count(); ++v)
                    if (b.voxel_alive(v) && b.voxel_rig_enabled(v)) low.push_back({b.voxel_target(v).y, v});
                std::sort(low.begin(), low.end());
                for (std::size_t k = 0; k < std::min<std::size_t>(5, low.size()); ++k)
                    std::fprintf(stderr, "  low %.3f joint %s\n", low[k].first, b.joint_names()[b.voxel_joints(low[k].second)[0]].c_str());
            }
            log("recovery", "squat reached; rising");
        }
        return;
    }
    // Rise: feet fixed, root up to standing height.
    const double v = smooth(std::min(1.0, rec_.t / config_.rise_time));
    MotorRoot root = rec_.squat_root;
    // Standing height above where the feet end up (on the ground).
    root.position.y = rec_.squat_root.position.y + (stand_height_ - rec_.squat_root.position.y) * v;
    std::vector<double> a = rec_.squat_angles;
    for (std::size_t d = 0; d < a.size(); ++d) a[d] = rec_.squat_angles[d] + (neutral_[d] - rec_.squat_angles[d]) * v;
    for (std::size_t i = 0; i < legs_.size(); ++i) {
        // A foot still above the ground at the end of the gather (something
        // else was lowest) comes down to it during the rise.
        Vec3 foot = rec_.feet[i];
        foot.y += (motor_.contact_rest(legs_[i]).y - foot.y) * v;
        (void)level_foot_ik(legs_[i], foot, root, a);
    }
    runtime_->set_pose(motor_.joint_transforms(a, root));
    if (v < 1.0) return;

    // Hand over to standing.
    motor_.snap(a);
    motor_.set_yaw(rec_.yaw);
    yaw_ = rec_.yaw;
    std::vector<MotorSupport> sup;
    for (std::size_t i = 0; i < legs_.size(); ++i) {
        Foot& f = feet_[static_cast<std::size_t>(legs_[i])];
        f.planted = true;
        f.point = Vec3{rec_.feet[i].x, motor_.contact_rest(legs_[i]).y, rec_.feet[i].z};
        f.yaw = rec_.yaw;
        f.share = f.share_from = 1.0 / static_cast<double>(legs_.size());
        sup.push_back({legs_[i], f.point, f.share});
    }
    motor_.set_supports(sup);
    plan_ = a;
    root_des_ = root.position;
    last_root_ = root.position;
    stance_ = swing_ = -1;
    status_.stance_chain = status_.swing_chain = -1;
    steps_taken_ = false;
    step_stride_ = 0.0;
    outside_time_ = 0.0;
    intent_.kind = IntentKind::Stand;
    rec_.phase = 0;
    recovery_outcome_ = "recovered";
    seen_revision_ = ~std::uint64_t{0};
    refresh_capability(true);
    log("recovery", "standing");
    set_mode(ControlMode::Stand, "recovered from the fall");
}

} // namespace sarx
