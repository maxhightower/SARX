#include "sarx/adaptive_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace sarx {
namespace {

std::string fmt(const char* f, double a, double b = 0.0) {
    char buf[160];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}
Vec3 lerp(const Vec3& a, const Vec3& b, double t) { return a + (b - a) * t; }
double smooth(double u) { u = std::clamp(u, 0.0, 1.0); return u * u * (3.0 - 2.0 * u); }
Vec3 flat(Vec3 v) { v.y = 0.0; return v; }
double approach(double from, double to, double max_step) { return from + std::clamp(to - from, -max_step, max_step); }

} // namespace

const char* control_mode_name(ControlMode m) {
    switch (m) {
    case ControlMode::Stand: return "stand";
    case ControlMode::Walk: return "walk";
    case ControlMode::Stopping: return "stopping";
    case ControlMode::Reach: return "reach";
    case ControlMode::SingleSupport: return "single_support";
    case ControlMode::Falling: return "falling";
    case ControlMode::Down: return "down";
    case ControlMode::Recovering: return "recovering";
    }
    return "?";
}

AdaptiveController::AdaptiveController(const BoundAnatomy& bound, AnatomicalRuntime& runtime, ControllerConfig config,
                                       CapabilityThresholds thresholds, MotorConfig motor)
    : bound_(&bound), runtime_(&runtime), config_(std::move(config)), model_(bound, runtime, thresholds),
      motor_(bound, model_, runtime, motor) {
    neutral_.assign(motor_.dof_count(), 0.0);
    for (const auto& kv : bound.schema.neutral_pose) {
        const int d = motor_.find_dof(kv.first);
        if (d >= 0) neutral_[static_cast<std::size_t>(d)] = kv.second;
    }
    motor_.snap(neutral_);
    plan_ = motor_.angles();
    feet_.assign(motor_.chain_count(), {});
    status_.leg_scale.assign(motor_.chain_count(), 1.0);
    leg_stiff_.assign(motor_.chain_count(), 1.0);
    for (std::size_t c = 0; c < motor_.chain_count(); ++c) {
        if (motor_.chain_type(static_cast<int>(c)) == "leg") legs_.push_back(static_cast<int>(c));
        else arms_.push_back(static_cast<int>(c));
        feet_[c].planted = false;
    }
    root_des_ = motor_.root_rest();
    for (const int c : legs_) {
        Foot& f = feet_[static_cast<std::size_t>(c)];
        f.planted = true;
        f.point = motor_.contact(c);
        f.share = 1.0 / static_cast<double>(legs_.size());
    }
    soles_.assign(motor_.chain_count(), {});
    for (const int c : legs_) {
        Sole so{1e9, -1e9, 1e9, -1e9};
        const Vec3 at = motor_.contact_rest(c);
        const double half = 0.5 * bound.desc.voxel_size;
        for (std::size_t v = 0; v < bound.desc.voxels.size(); ++v) {
            const auto& regions = bound.chains[static_cast<std::size_t>(c)].contact_regions;
            if (std::find(regions.begin(), regions.end(), bound.voxel_region[v]) == regions.end()) continue;
            const Vec3 p = runtime.body().voxel_rest_center(static_cast<std::uint32_t>(v)) - at;
            so.min_x = std::min(so.min_x, p.x - half); so.max_x = std::max(so.max_x, p.x + half);
            so.min_z = std::min(so.min_z, p.z - half); so.max_z = std::max(so.max_z, p.z + half);
        }
        soles_[static_cast<std::size_t>(c)] = so;
        if (std::getenv("SARX_BAL_DEBUG")) std::fprintf(stderr, "sole %d x[%.3f %.3f] z[%.3f %.3f] contact=(%.3f %.3f %.3f) root=(%.3f %.3f %.3f)\n", c, so.min_x, so.max_x, so.min_z, so.max_z, at.x, at.y, at.z, motor_.root_rest().x, motor_.root_rest().y, motor_.root_rest().z);
    }
    // The shoulder DOF that moves the hand fore-aft at the neutral posture.
    arm_swing_dof_.assign(motor_.chain_count(), -1);
    arm_swing_sign_.assign(motor_.chain_count(), 1.0);
    for (const int c : arms_) {
        double best = 0.0;
        const Vec3 base = motor_.effector(c, plan_, motor_.root());
        for (std::size_t i = 0; i < motor_.chain_dofs(c).size() && i < 3; ++i) {
            const int d = motor_.chain_dofs(c)[i];
            std::vector<double> a = plan_;
            a[static_cast<std::size_t>(d)] += 0.05;
            const double dz = dot(motor_.effector(c, a, motor_.root()) - base, bound.schema.forward);
            if (std::abs(dz) > std::abs(best)) { best = dz; arm_swing_dof_[static_cast<std::size_t>(c)] = d; }
        }
        arm_swing_sign_[static_cast<std::size_t>(c)] = best >= 0.0 ? 1.0 : -1.0;
    }
    if (legs_.size() >= 2)
        stance_width_ = length(flat(motor_.contact_rest(legs_[0]) - motor_.contact_rest(legs_[1])));
    stand_height_ = nominal_height_ = motor_.root_rest().y - config_.stand_crouch;
    root_des_.y = stand_height_;
    last_root_ = motor_.root().position;
    refresh_capability(true);
    leg_length_ = 0.0;
    for (const int c : legs_) leg_length_ = std::max(leg_length_, snapshot_.chains[static_cast<std::size_t>(c)].reach);
    for (const int c : legs_) status_.leg_scale[static_cast<std::size_t>(c)] = plan_stride(c);
    std::vector<MotorSupport> sup;
    for (const int c : legs_) sup.push_back({c, feet_[static_cast<std::size_t>(c)].point, feet_[static_cast<std::size_t>(c)].share});
    motor_.set_supports(sup);
    runtime_->set_pose(motor_.joint_transforms());
    runtime_->snap_to_pose();
    status_.reason = "initial stance";
}

void AdaptiveController::log(const std::string& kind, const std::string& detail) {
    events_.push_back({time_, runtime_->tick(), kind, detail});
}

void AdaptiveController::set_mode(ControlMode mode, const std::string& reason) {
    if (status_.mode != mode || status_.reason != reason) log("mode", std::string(control_mode_name(mode)) + ": " + reason);
    status_.mode = mode;
    status_.reason = reason;
    last_plan_change_ = time_;
}

void AdaptiveController::set_intent(const Intent& intent) {
    intent_ = intent;
    reach_tried_.clear();
    if (intent.kind == IntentKind::Reach) status_.action_result.clear();
    const char* names[] = {"stand", "walk", "reach"};
    log("intent", names[static_cast<int>(intent.kind)]);
}

bool AdaptiveController::leg_usable(int chain) const {
    const ChainCapability& c = snapshot_.chains[static_cast<std::size_t>(chain)];
    return snapshot_.complete && !snapshot_.rig_released && c.status != CapabilityStatus::Invalid && c.status != CapabilityStatus::Unknown;
}

bool AdaptiveController::leg_bearing(int chain) const {
    // Anatomically present and able to hold single support in at least the
    // most conservative planned posture (always true for the ablation).
    return leg_usable(chain) && status_.leg_scale[static_cast<std::size_t>(chain)] > 0.0;
}

std::vector<int> AdaptiveController::usable_legs() const {
    std::vector<int> out;
    for (const int c : legs_)
        if (leg_bearing(c)) out.push_back(c);
    return out;
}

double AdaptiveController::crouch_for(double stride, double k) const {
    // k = 1: nominal knee flexion reserve; k = 0: stiff-legged (the leg is
    // exactly straight at the ends of single support).
    const double r = 0.7 * stride + 0.02 * k;
    const double l = leg_length_;
    if (r >= l) return l;
    return std::max(config_.stand_crouch * k, l - std::sqrt(l * l - r * r) + config_.crouch_margin * k);
}

MotorRoot AdaptiveController::desired_root() const {
    MotorRoot r;
    r.position = root_des_;
    r.yaw = yaw_;
    return r;
}

int AdaptiveController::twist_dof(int chain) const {
    for (const int d : motor_.chain_dofs(chain))
        if (std::abs(motor_.dof_axis(d).y) > 0.9) return d;
    return -1;
}

double AdaptiveController::plan_stride(int chain, std::string* why, double* stiffness) const {
    if (!leg_usable(chain)) {
        if (why) *why = motor_.chain_name(chain) + " unusable: " + snapshot_.chains[static_cast<std::size_t>(chain)].reason;
        return 0.0;
    }
    if (stiffness) *stiffness = 1.0;
    if (!config_.adapt) return 1.0;
    const Rotation yq = axis_angle({0, 1, 0}, yaw_);
    const Vec3 fwd = rotate(yq, bound_->schema.forward);
    const Vec3 home = rotate(yq, flat(motor_.contact_rest(chain) - motor_.root_rest()));
    const Vec3 foot = feet_[static_cast<std::size_t>(chain)].point;
    std::string limiting, last;
    for (const double scale : config_.stride_scales) {
        const double stride = scale * config_.step_length;
        for (const double k : {1.0, 0.5, 0.0}) {
            double worst = 0.0, ik_error = 0.0;
            bool solved = true;
            for (const double f : {-0.3 * stride, 0.0, 0.5 * stride}) {
                MotorRoot root;
                root.yaw = yaw_;
                root.position = Vec3{foot.x, 0.0, foot.z} - home * (1.0 - config_.lateral_shift) + fwd * f;
                root.position.y = motor_.root_rest().y - crouch_for(stride, k);
                std::vector<double> a = plan_;
                for (const int d : motor_.chain_dofs(chain)) a[static_cast<std::size_t>(d)] = 0.0;
                const auto ik = motor_.solve_ik(chain, foot, root, a, true, {48, config_.leg_ik.tolerance, config_.leg_ik.damping, config_.leg_ik.max_step},
                                                {twist_dof(chain)});
                solved = solved && ik.converged;
                if (!ik.converged) ik_error = std::max(ik_error, ik.error);
                worst = std::max(worst, motor_.static_utilisation(chain, a, root, {{chain, foot, 1.0}}, &limiting));
            }
            if (solved && worst <= 1.0 / config_.commit_margin) {
                if (stiffness) *stiffness = k;
                return scale;
            }
            if (!solved) {
                // The posture itself is unreachable: say so instead of
                // reporting a torque budget that was never the limit.
                std::size_t passive = 0;
                for (const int d : motor_.chain_dofs(chain)) passive += motor_.dof(d).passive ? 1u : 0u;
                last = fmt("foot placement unreachable (IK error %.3f m", ik_error)
                    + (passive > 0 ? fmt(", %d of %d joint axes have no modelled actuator)", static_cast<int>(passive), static_cast<int>(motor_.chain_dofs(chain).size()))
                                   : std::string(")"));
            } else {
                last = limiting + (std::isfinite(worst) ? fmt(" needs %.0f%% of its budget", 100.0 * worst) : std::string(" has no torque in the needed direction"));
            }
        }
    }
    if (why) *why = motor_.chain_name(chain) + " cannot hold single support: " + last;
    return 0.0;
}

void AdaptiveController::refresh_capability(bool force) {
    if (!force && runtime_->revision() == seen_revision_) return;
    seen_revision_ = runtime_->revision();
    snapshot_ = model_.evaluate(*runtime_);
    motor_.set_capability(snapshot_, *runtime_);
    if (force) return;
    ++status_.replans;
    std::string detail;
    for (const int c : legs_) {
        std::string why;
        const double before = status_.leg_scale[static_cast<std::size_t>(c)];
        double k = 1.0;
        const double now = std::min(before, plan_stride(c, &why, &k));  // capability never rises
        status_.leg_scale[static_cast<std::size_t>(c)] = now;
        leg_stiff_[static_cast<std::size_t>(c)] = std::min(leg_stiff_[static_cast<std::size_t>(c)], k);
        detail += motor_.chain_name(c) + fmt(" stride %.2f knee reserve %.1f", now, leg_stiff_[static_cast<std::size_t>(c)]) + (why.empty() ? "" : " (" + why + ")") + "; ";
    }
    for (const int c : arms_)
        detail += motor_.chain_name(c) + " " + capability_status_name(snapshot_.chains[static_cast<std::size_t>(c)].status)
            + fmt(" motor %.2f; ", snapshot_.chains[static_cast<std::size_t>(c)].motor_capacity);
    // Standing posture: straighten the knees when the nominal slight crouch
    // can no longer be held.
    if (config_.adapt) {
        const std::vector<int> ok = usable_legs();
        for (const double crouch : {config_.stand_crouch, 0.5 * config_.stand_crouch, 0.0}) {
            MotorRoot root = desired_root();
            root.position.y = motor_.root_rest().y - crouch;
            double worst = 0.0;
            for (const int c : ok) {
                std::vector<double> a = plan_;
                const Vec3 foot = feet_[static_cast<std::size_t>(c)].point;
                (void)motor_.solve_ik(c, foot, root, a, true, config_.leg_ik, {twist_dof(c)});
                worst = std::max(worst, motor_.static_utilisation(c, a, root, {{c, foot, 1.0 / static_cast<double>(std::max<std::size_t>(1, ok.size()))}}));
            }
            stand_height_ = root.position.y;
            if (worst <= 1.0 / config_.commit_margin) break;
        }
        detail += fmt("stand crouch %.3f m", motor_.root_rest().y - stand_height_);
    }
    log("replan", detail);
    if ((status_.mode == ControlMode::Walk || status_.mode == ControlMode::Stopping) && phase_ == Phase::Single) retarget_step();
    if (config_.adapt && config_.predictive && status_.mode == ControlMode::Walk) predict_pending_ = true;
}

std::vector<AdaptiveController::GaitCandidate> AdaptiveController::gait_candidates() const {
    // Fixed candidate family around the reactive plan: the reactive plan
    // itself, every listed stride scale at the reactive knee reserve, every
    // knee reserve at the reactive stride, the unadapted gait, and stopping.
    std::vector<GaitCandidate> out;
    auto push = [&](const std::string& label, int leg, double scale, double k, bool stop) {
        GaitCandidate c;
        c.label = label;
        c.leg_scale = status_.leg_scale;
        c.leg_stiff = leg_stiff_;
        if (leg >= 0) {
            c.leg_scale[static_cast<std::size_t>(leg)] = scale;
            c.leg_stiff[static_cast<std::size_t>(leg)] = k;
        }
        c.stop = stop;
        for (const GaitCandidate& o : out)
            if (o.leg_scale == c.leg_scale && o.leg_stiff == c.leg_stiff && o.stop == c.stop) return;
        out.push_back(std::move(c));
    };
    push("reactive", -1, 0.0, 0.0, false);
    // The most impaired leg is the one the candidates vary.
    int leg = -1;
    for (const int c : legs_)
        if (leg < 0 || status_.leg_scale[static_cast<std::size_t>(c)] + leg_stiff_[static_cast<std::size_t>(c)]
                           < status_.leg_scale[static_cast<std::size_t>(leg)] + leg_stiff_[static_cast<std::size_t>(leg)]) leg = c;
    if (leg < 0 || status_.leg_scale[static_cast<std::size_t>(leg)] <= 0.0) return out;
    const double s0 = status_.leg_scale[static_cast<std::size_t>(leg)], k0 = leg_stiff_[static_cast<std::size_t>(leg)];
    for (const double sc : config_.stride_scales) push(fmt("stride %.2f", sc) + fmt(" knee %.1f", k0), leg, sc, k0, false);
    for (const double k : {1.0, 0.5, 0.0}) push(fmt("stride %.2f", s0) + fmt(" knee %.1f", k), leg, s0, k, false);
    push("unadapted", leg, 1.0, 1.0, false);
    push("stop", -1, 0.0, 0.0, true);
    return out;
}

double AdaptiveController::support_drift_limit() const {
    double len = 1e9;
    for (const int c : legs_) {
        const Sole& so = soles_[static_cast<std::size_t>(c)];
        len = std::min(len, std::max(so.max_x - so.min_x, so.max_z - so.min_z));
    }
    return 0.5 * len;
}

void AdaptiveController::apply_candidate(const GaitCandidate& c, const std::string& detail) {
    predict_pending_ = false;
    for (const int l : legs_) {
        status_.leg_scale[static_cast<std::size_t>(l)] = c.leg_scale[static_cast<std::size_t>(l)];
        leg_stiff_[static_cast<std::size_t>(l)] = c.leg_stiff[static_cast<std::size_t>(l)];
    }
    if (c.stop) {
        intent_.kind = IntentKind::Stand;
        if (status_.mode == ControlMode::Walk) set_mode(ControlMode::Stopping, "predicted: stopping is the only safe option");
    }
    if (!detail.empty()) log("predict", detail);
    if ((status_.mode == ControlMode::Walk || status_.mode == ControlMode::Stopping) && phase_ == Phase::Single) retarget_step();
}

void AdaptiveController::fall(const std::string& reason) {
    if (status_.mode == ControlMode::Falling || status_.mode == ControlMode::Down) return;
    if (reach_chain_ >= 0) status_.action_result = "failed: fell during reach";
    reach_chain_ = status_.reach_chain = -1;
    log("fall", reason);
    set_mode(ControlMode::Falling, reason);
    fall_time_ = 0.0;
    motor_.relax();
    runtime_->release_rig();
}

AdaptiveController::ReachCheck AdaptiveController::check_reach(int chain, const Vec3& target, double payload, double margin) const {
    ReachCheck r;
    const ChainCapability& cc = snapshot_.chains[static_cast<std::size_t>(chain)];
    if (cc.status == CapabilityStatus::Invalid || cc.status == CapabilityStatus::Unknown || cc.reach <= 0.0) {
        r.reason = motor_.chain_name(chain) + " unavailable: " + cc.reason;
        return r;
    }
    const MotorRoot root = desired_root();
    std::vector<double> a = plan_;
    r.distance = length(target - motor_.chain_base(chain, a, root));
    if (r.distance > config_.reach_extent * cc.reach) {
        r.reason = motor_.chain_name(chain) + fmt(" out of reach: target %.2f m from the shoulder, usable length %.2f m", r.distance, config_.reach_extent * cc.reach);
        return r;
    }
    MotorSkeleton probe = motor_;
    probe.set_payload(chain, payload);
    const auto ik = probe.solve_ik(chain, target, root, a, false, {96, config_.arm_ik.tolerance, config_.arm_ik.damping, config_.arm_ik.max_step});
    r.ik_error = ik.error;
    r.solution = a;
    if (ik.error > config_.reach_tolerance) {
        r.reason = motor_.chain_name(chain) + fmt(" has no pose reaching the target within joint limits (best %.3f m)", ik.error);
        return r;
    }
    std::string limiting;
    r.utilisation = probe.static_utilisation(chain, a, root, {}, &limiting);
    if (r.utilisation > 1.0 / margin) {
        r.reason = motor_.chain_name(chain) + " cannot hold the target pose: " + limiting
            + (std::isfinite(r.utilisation) ? fmt(" needs %.0f%% of its torque budget", 100.0 * r.utilisation) : std::string(" has no torque in the needed direction"));
        return r;
    }
    r.feasible = true;
    return r;
}

void AdaptiveController::start_reach() {
    std::vector<int> order;
    for (const int c : arms_)
        if (motor_.chain_name(c) == intent_.arm) order.push_back(c);
    std::vector<int> rest = arms_;
    std::sort(rest.begin(), rest.end(), [&](int a, int b) {
        const double da = length(intent_.target - motor_.chain_base(a, plan_, desired_root()));
        const double db = length(intent_.target - motor_.chain_base(b, plan_, desired_root()));
        return da != db ? da < db : a < b;
    });
    for (const int c : rest)
        if (std::find(order.begin(), order.end(), c) == order.end()) order.push_back(c);
    std::string reasons;
    for (const int c : order) {
        if (std::find(reach_tried_.begin(), reach_tried_.end(), c) != reach_tried_.end()) {
            reasons += motor_.chain_name(c) + " already abandoned; ";
            continue;
        }
        const ReachCheck chk = check_reach(c, intent_.target, intent_.payload, config_.commit_margin);
        if (!chk.feasible) {
            reasons += chk.reason + "; ";
            continue;
        }
        reach_chain_ = status_.reach_chain = c;
        reach_from_ = motor_.effector(c);
        reach_time_ = reach_within_ = 0.0;
        motor_.set_payload(c, intent_.payload);
        log("reach", "commit " + motor_.chain_name(c) + fmt(" (utilisation %.0f%%, distance %.2f m)", 100.0 * chk.utilisation, chk.distance)
            + (reasons.empty() ? "" : " after rejecting: " + reasons));
        set_mode(ControlMode::Reach, "reaching with " + motor_.chain_name(c));
        return;
    }
    status_.action_result = "failed: " + reasons;
    log("reach", "infeasible: " + reasons);
    intent_.kind = IntentKind::Stand;
    set_mode(ControlMode::Stand, "reach infeasible: " + reasons);
}

void AdaptiveController::abandon_reach(const std::string& why) {
    if (reach_chain_ < 0) return;
    log("reach", "abandon " + motor_.chain_name(reach_chain_) + ": " + why);
    motor_.set_payload(reach_chain_, 0.0);
    reach_tried_.push_back(reach_chain_);
    reach_chain_ = status_.reach_chain = -1;
}

// The heading only changes while a foot is in the air, so the swing phase
// covers the turn commanded for the whole step period (swing + double support).
double AdaptiveController::turn_gain() const {
    return phase_duration_ > 1e-6 ? (phase_duration_ + config_.double_support_time) / phase_duration_ : 1.0;
}

void AdaptiveController::step_targets(double stride, double previous, Vec3& swing_to, Vec3& root_to) const {
    const double yaw_land = yaw_ + (closing_step_ ? 0.0 : turn_gain() * intent_.turn_rate * std::max(0.0, phase_duration_ - phase_time_));
    const Rotation yq = axis_angle({0, 1, 0}, yaw_land);
    const Vec3 fwd = rotate(yq, bound_->schema.forward);
    const Vec3 home_st = rotate(yq, flat(motor_.contact_rest(stance_) - motor_.root_rest()));
    const Vec3 home_sw = rotate(yq, flat(motor_.contact_rest(swing_) - motor_.root_rest()));
    const Foot& st = feet_[static_cast<std::size_t>(stance_)];
    swing_to = st.point - home_st + home_sw + fwd * stride;
    swing_to.y = motor_.contact_rest(swing_).y;
    root_to = st.point - home_st * (1.0 - config_.lateral_shift) + fwd * (0.5 * stride);
    const double k = std::min(leg_stiff_[static_cast<std::size_t>(stance_)], leg_stiff_[static_cast<std::size_t>(swing_)]);
    root_to.y = motor_.root_rest().y - crouch_for(std::max(stride, previous), k);
}

void AdaptiveController::begin_step(int swing, bool closing) {
    int stance = -1;
    for (const int c : legs_)
        if (c != swing) stance = c;
    stance_ = stance;
    swing_ = swing;
    closing_step_ = closing;
    // Both legs must be able to hold the posture this stride implies.
    const double scale = std::min(status_.leg_scale[static_cast<std::size_t>(stance)], status_.leg_scale[static_cast<std::size_t>(swing)])
        * std::clamp(intent_.speed_scale, 0.1, 1.0);
    double stride = closing ? 0.0 : scale * config_.step_length;
    previous_stride_ = step_stride_;
    if (!steps_taken_ && !closing) stride *= 0.5;
    first_step_ = !steps_taken_;
    steps_taken_ = true;
    step_stride_ = stride;
    status_.stride_scale = closing ? 0.0 : scale;
    phase_ = Phase::Single;
    phase_time_ = 0.0;
    // Less time on the weaker leg.
    phase_duration_ = config_.single_support_time * (0.6 + 0.4 * status_.leg_scale[static_cast<std::size_t>(stance)]);
    Foot& st = feet_[static_cast<std::size_t>(stance)];
    Foot& sw = feet_[static_cast<std::size_t>(swing)];
    swing_from_ = sw.point;
    sw.planted = false;
    sw.share = 0.0;
    st.share = 1.0;
    root_from_ = root_des_;
    step_targets(stride, previous_stride_, swing_to_, root_to_);
    status_.stance_chain = stance;
    status_.swing_chain = swing;
}

void AdaptiveController::retarget_step() {
    // Capability changed during a step: shorten / stiffen the step already in
    // flight, keeping the interpolated targets continuous.
    if (closing_step_ || stance_ < 0 || swing_ < 0) return;
    const double scale = std::min(status_.leg_scale[static_cast<std::size_t>(stance_)], status_.leg_scale[static_cast<std::size_t>(swing_)])
        * std::clamp(intent_.speed_scale, 0.1, 1.0);
    const double stride = std::min(step_stride_, scale * config_.step_length * (first_step_ ? 0.5 : 1.0));
    Vec3 swing_to{}, root_to{};
    step_targets(stride, std::min(previous_stride_, stride), swing_to, root_to);
    const double u = phase_duration_ > 0.0 ? std::min(1.0, phase_time_ / phase_duration_) : 1.0;
    const double su = smooth(u);
    if (su < 0.9) {
        const Vec3 cur = lerp(swing_from_, swing_to_, su);
        swing_from_ = (cur - swing_to * su) / (1.0 - su);
    }
    if (u < 0.9) {
        const Vec3 cur = root_des_;
        root_from_.x = (cur.x - root_to.x * u) / (1.0 - u);
        root_from_.z = (cur.z - root_to.z * u) / (1.0 - u);
        root_from_.y = (cur.y - root_to.y * su) / (1.0 - su);
    }
    swing_to_ = swing_to;
    root_to_ = root_to;
    step_stride_ = stride;
    status_.stride_scale = scale;
    log("gait", "step in flight retargeted" + fmt(": stride %.3f m, root height %.3f m", stride, root_to.y));
}

void AdaptiveController::update_walk(double dt) {
    phase_time_ += dt;
    const double u = phase_duration_ > 0.0 ? std::min(1.0, phase_time_ / phase_duration_) : 1.0;
    if (phase_ == Phase::Double) {
        if (!leg_bearing(stance_) && swing_ >= 0 && leg_bearing(swing_)) {
            // The leg about to take the weight can no longer hold it: go back.
            std::swap(stance_, swing_);
            phase_time_ = 0.0;
            const Rotation yq = axis_angle({0, 1, 0}, yaw_);
            const Vec3 home = rotate(yq, flat(motor_.contact_rest(stance_) - motor_.root_rest()));
            root_from_ = root_des_;
            root_to_ = feet_[static_cast<std::size_t>(stance_)].point - home * (1.0 - config_.lateral_shift);
            root_to_.y = root_des_.y;
            for (const int c : legs_) feet_[static_cast<std::size_t>(c)].share_from = feet_[static_cast<std::size_t>(c)].share;
            status_.stance_chain = stance_;
            log("gait", "weight returned to " + motor_.chain_name(stance_));
            return;
        }
        // Weight transfer onto the next stance foot.
        root_des_ = lerp(root_from_, root_to_, smooth(u));
        for (const int c : legs_) {
            Foot& f = feet_[static_cast<std::size_t>(c)];
            f.share = f.share_from + ((c == stance_ ? 1.0 : 0.0) - f.share_from) * smooth(u);
        }
        if (u >= 1.0) begin_step(swing_, status_.mode == ControlMode::Stopping);
        return;
    }
    if (!closing_step_) yaw_ += turn_gain() * intent_.turn_rate * dt;
    root_des_ = lerp(root_from_, root_to_, u);
    root_des_.y = root_from_.y + (root_to_.y - root_from_.y) * smooth(u);
    gait_cycle_ = u;
    if (u < 1.0) return;
    // Touchdown: plant where the foot actually is.
    Foot& sw = feet_[static_cast<std::size_t>(swing_)];
    const Vec3 actual = motor_.contact(swing_);
    sw.point = {actual.x, motor_.contact_rest(swing_).y, actual.z};
    sw.yaw = yaw_;
    sw.planted = true;
    if (closing_step_) {
        steps_taken_ = false;
        step_stride_ = 0.0;
        status_.stance_chain = status_.swing_chain = -1;
        set_mode(ControlMode::Stand, intent_.kind == IntentKind::Walk ? status_.reason : "stopped");
        return;
    }
    // Next: double support shifting onto the foot that just landed.
    const int new_stance = swing_;
    swing_ = stance_;
    stance_ = new_stance;
    phase_ = Phase::Double;
    phase_time_ = 0.0;
    phase_duration_ = config_.double_support_time;
    for (const int c : legs_) feet_[static_cast<std::size_t>(c)].share_from = feet_[static_cast<std::size_t>(c)].share;
    const Rotation yq = axis_angle({0, 1, 0}, yaw_);
    const Vec3 fwd = rotate(yq, bound_->schema.forward);
    const Vec3 home = rotate(yq, flat(motor_.contact_rest(stance_) - motor_.root_rest()));
    root_from_ = root_des_;
    // Trail the new stance foot by 0.3 stride, but never so far that the root
    // leaves the sole behind the heel: the rest root-over-contact offset plus
    // the heel extent bounds the back-off (rigs differ in where the contact
    // point sits on the foot).
    const Sole& so = soles_[static_cast<std::size_t>(stance_)];
    const double ahead = dot(flat(motor_.root_rest() - motor_.contact_rest(stance_)), bound_->schema.forward);
    double heel = 0.0;  // distance of the sole's rear edge behind the contact point (rest frame)
    for (const double x : {so.min_x, so.max_x})
        for (const double z : {so.min_z, so.max_z}) heel = std::max(heel, -dot(Vec3{x, 0.0, z}, bound_->schema.forward));
    const double backoff = std::clamp(ahead + heel - config_.heel_margin, 0.0, 0.3 * step_stride_);
    root_to_ = feet_[static_cast<std::size_t>(stance_)].point - home * (1.0 - config_.lateral_shift) - fwd * backoff;
    root_to_.y = root_des_.y;
    status_.stance_chain = stance_;
    status_.swing_chain = -1;
}

void AdaptiveController::plan_legs() {
    const MotorRoot root = desired_root();
    for (const int c : legs_) {
        const Foot& f = feet_[static_cast<std::size_t>(c)];
        const int td = twist_dof(c);
        if (!leg_usable(c)) {
            for (const int d : motor_.chain_dofs(c)) motor_.set_target(d, 0.0);
            continue;
        }
        Vec3 target = f.point;
        const bool stepping = (status_.mode == ControlMode::Walk || status_.mode == ControlMode::Stopping) && phase_ == Phase::Single && c == swing_;
        if (!f.planted && !stepping) {
            // Unloaded leg: held just clear of the ground under its hip.
            target = Vec3{root.position.x, 0.0, root.position.z} + rotate(axis_angle({0, 1, 0}, yaw_), flat(motor_.contact_rest(c) - motor_.root_rest()));
            target.y = motor_.contact_rest(c).y + 0.03;
            if (td >= 0) plan_[static_cast<std::size_t>(td)] *= 0.9;
        } else if (!f.planted) {
            const double u = phase_duration_ > 0.0 ? std::min(1.0, phase_time_ / phase_duration_) : 1.0;
            target = lerp(swing_from_, swing_to_, smooth(u));
            target.y += config_.clearance * std::sin(3.14159265358979323846 * u);
            if (td >= 0) plan_[static_cast<std::size_t>(td)] *= 0.9;
        } else if (td >= 0) {
            plan_[static_cast<std::size_t>(td)] = std::clamp((f.yaw - yaw_) * (motor_.dof_axis(td).y > 0 ? 1.0 : -1.0),
                                                              motor_.dof_min(td), motor_.dof_max(td));
        }
        motor_.solve_ik(c, target, root, plan_, true, config_.leg_ik, {td});
        for (const int d : motor_.chain_dofs(c)) motor_.set_target(d, plan_[static_cast<std::size_t>(d)]);
    }
}

void AdaptiveController::plan_arms(double dt) {
    const bool walking = status_.mode == ControlMode::Walk || status_.mode == ControlMode::Stopping;
    for (const int c : arms_) {
        if (c == reach_chain_ && status_.mode == ControlMode::Reach) {
            const double dist = length(intent_.target - reach_from_);
            const double s = dist > 1e-6 ? std::min(1.0, config_.reach_speed * reach_time_ / dist) : 1.0;
            const Vec3 goal = lerp(reach_from_, intent_.target, smooth(s));
            motor_.solve_ik(c, goal, desired_root(), plan_, false, config_.arm_ik);
            for (const int d : motor_.chain_dofs(c)) motor_.set_target(d, plan_[static_cast<std::size_t>(d)]);
            continue;
        }
        // Neutral posture, with a contralateral swing while walking.
        for (const int d : motor_.chain_dofs(c)) {
            double goal = neutral_[static_cast<std::size_t>(d)];
            if (walking && phase_ == Phase::Single && swing_ >= 0 && d == arm_swing_dof_[static_cast<std::size_t>(c)]) {
                // Swing against the same-side leg.
                const double dir = motor_.chain_side(c) == motor_.chain_side(swing_) ? -1.0 : 1.0;
                goal += arm_swing_sign_[static_cast<std::size_t>(c)] * dir * config_.arm_swing * status_.stride_scale * -std::cos(3.14159265358979323846 * gait_cycle_);
            }
            plan_[static_cast<std::size_t>(d)] = approach(plan_[static_cast<std::size_t>(d)], goal, 2.5 * dt);
            motor_.set_target(d, plan_[static_cast<std::size_t>(d)]);
        }
    }
}

// Signed distance (positive inside) from p to the convex hull of pts, in the
// ground plane.
static double support_margin(const Vec3& p, std::vector<Vec3> pts) {
    if (pts.empty()) return -std::numeric_limits<double>::infinity();
    std::sort(pts.begin(), pts.end(), [](const Vec3& a, const Vec3& b) { return a.x != b.x ? a.x < b.x : a.z < b.z; });
    auto turn = [](const Vec3& o, const Vec3& a, const Vec3& b) { return (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x); };
    std::vector<Vec3> h(2 * pts.size());
    std::size_t k = 0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        while (k >= 2 && turn(h[k - 2], h[k - 1], pts[i]) <= 0.0) --k;
        h[k++] = pts[i];
    }
    for (std::size_t i = pts.size() - 1, t = k + 1; i > 0; --i) {
        while (k >= t && turn(h[k - 2], h[k - 1], pts[i - 1]) <= 0.0) --k;
        h[k++] = pts[i - 1];
    }
    h.resize(k > 1 ? k - 1 : k);
    if (h.size() < 3) return -length(Vec3{p.x - h[0].x, 0.0, p.z - h[0].z});
    double inside = std::numeric_limits<double>::infinity(), outside = std::numeric_limits<double>::infinity();
    bool in = true;
    for (std::size_t i = 0; i < h.size(); ++i) {
        const Vec3& a = h[i];
        const Vec3& b = h[(i + 1) % h.size()];
        const double ex = b.x - a.x, ez = b.z - a.z, len = std::sqrt(ex * ex + ez * ez);
        if (len < 1e-12) continue;
        const double signed_d = (ex * (p.z - a.z) - ez * (p.x - a.x)) / len;  // > 0: left of the edge (inside, CCW hull)
        if (signed_d < 0.0) in = false;
        inside = std::min(inside, signed_d);
        const double t = std::clamp(((p.x - a.x) * ex + (p.z - a.z) * ez) / (len * len), 0.0, 1.0);
        const double dx = p.x - (a.x + ex * t), dz = p.z - (a.z + ez * t);
        outside = std::min(outside, std::sqrt(dx * dx + dz * dz));
    }
    return in ? inside : -outside;
}

void AdaptiveController::monitor(double dt) {
    const MotorRoot& root = motor_.root();
    const Vec3 com = motor_.center_of_mass();
    // Support polygon: convex hull of the planted soles (rest footprint of the
    // contact regions, placed at each plant position and heading).
    std::vector<Vec3> hull;
    std::size_t planted = 0;
    auto add_sole = [&](int c, const Vec3& at, double yaw) {
        const Rotation q = axis_angle({0, 1, 0}, yaw);
        const Sole& so = soles_[static_cast<std::size_t>(c)];
        for (const double x : {so.min_x, so.max_x})
            for (const double z : {so.min_z, so.max_z}) hull.push_back(at + rotate(q, Vec3{x, 0.0, z}));
    };
    for (const int c : legs_) {
        const Foot& f = feet_[static_cast<std::size_t>(c)];
        if (f.planted && leg_usable(c)) { add_sole(c, f.point, f.yaw); ++planted; }
    }
    // A step in progress extends the support to its committed foothold (only
    // while the swinging leg can still bear weight when it lands).
    const bool stepping = (status_.mode == ControlMode::Walk || status_.mode == ControlMode::Stopping) && phase_ == Phase::Single;
    if (stepping && planted == 1 && swing_ >= 0 && leg_bearing(swing_))
        add_sole(swing_, swing_to_, yaw_);
    const std::vector<Vec3>& pts = hull;
    status_.balance_margin = support_margin(com, hull);
    static const bool bal_debug = std::getenv("SARX_BAL_DEBUG") != nullptr;
    if (bal_debug && status_.balance_margin < -0.05) {
        double x0 = 1e9, x1 = -1e9, z0 = 1e9, z1 = -1e9;
        for (const auto& p : hull) { x0 = std::min(x0, p.x); x1 = std::max(x1, p.x); z0 = std::min(z0, p.z); z1 = std::max(z1, p.z); }
        std::fprintf(stderr, "bal t=%.3f margin=%.3f com=(%.3f %.3f) hull x[%.3f %.3f] z[%.3f %.3f] planted=%zu stepping=%d phase=%d swing=%d bearing=%d yaw=%.2f\n",
                     time_, status_.balance_margin, com.x, com.z, x0, x1, z0, z1, planted, stepping ? 1 : 0, static_cast<int>(phase_), swing_, swing_ >= 0 ? (leg_bearing(swing_) ? 1 : 0) : -1, yaw_);
    }
    const double ground = motor_.contact_rest(legs_.front()).y;
    status_.root_height_ratio = (root.position.y - ground) / (nominal_height_ - ground);
    const Vec3 delta = flat(root.position - last_root_);
    status_.distance += length(delta);
    status_.speed += (length(delta) / dt - status_.speed) * std::min(1.0, dt / 0.25);
    last_root_ = root.position;
    for (const int c : legs_) {
        const Foot& f = feet_[static_cast<std::size_t>(c)];
        if (f.planted && f.share > 0.5) {
            const Vec3 d = motor_.contact(c) - f.point;
            static const bool slip_debug = std::getenv("SARX_SLIP_DEBUG") != nullptr;
            if (slip_debug && length(d) > 0.02)
                std::fprintf(stderr, "slip t=%.3f %s d=(%.3f %.3f %.3f) share=%.2f phase=%d stance=%d swing=%d yaw=%.2f footyaw=%.2f\n", time_, motor_.chain_name(c).c_str(), d.x, d.y, d.z, f.share, static_cast<int>(phase_), stance_, swing_, yaw_, f.yaw);
            status_.foot_slip = std::max(status_.foot_slip, length(d));
        }
    }
    if (pts.empty()) { fall("no supporting contact"); return; }
    outside_time_ = status_.balance_margin < config_.balance_margin ? outside_time_ + dt : 0.0;
    if (outside_time_ > config_.balance_time) {
        fall("centre of mass outside the support region" + fmt(" (margin %.3f m)", status_.balance_margin));
        return;
    }
    if (status_.root_height_ratio < config_.collapse_height) {
        std::string who;
        for (const int c : legs_)
            for (const int d : motor_.chain_dofs(c))
                if (motor_.dof(d).saturated) who += motor_.dof_name(d) + " ";
        fall("support collapse (root at" + fmt(" %.0f%% of standing height); saturated: ", 100.0 * status_.root_height_ratio) + who);
    }
}

void AdaptiveController::update(double dt) {
    time_ += dt;
    if (status_.mode == ControlMode::Down) { update_down(dt); return; }
    if (status_.mode == ControlMode::Recovering) { update_recovery(dt); return; }
    if (status_.mode == ControlMode::Falling) {
        fall_time_ += dt;
        if (fall_time_ >= config_.fall_settle_time) set_mode(ControlMode::Down, status_.reason);
        return;
    }
    const std::uint64_t before = seen_revision_;
    refresh_capability(false);
    const bool changed = before != seen_revision_;
    if (snapshot_.rig_released) { fall("rig released"); return; }

    // ---- supports that no longer exist or can no longer bear load ----------------
    for (const int c : legs_) {
        Foot& f = feet_[static_cast<std::size_t>(c)];
        if (leg_bearing(c) || (!f.planted && c != swing_)) continue;
        const bool walking = status_.mode == ControlMode::Walk || status_.mode == ControlMode::Stopping;
        const bool was_swing = walking && phase_ == Phase::Single && c == swing_;
        const bool gone = !leg_usable(c);
        const ChainCapability& cc = snapshot_.chains[static_cast<std::size_t>(c)];
        std::string why = motor_.chain_name(c) + (cc.status == CapabilityStatus::Unknown ? " not drivable (" : " lost (") + cc.reason + ")";
        if (!gone) {
            (void)plan_stride(c, &why);
            // A weak leg that is carrying the body mid-stride cannot be
            // unloaded instantly: finish the step onto the other leg (the
            // walk logic stops) and let the torque-limited dynamics decide.
            if (walking && !was_swing) continue;
        }
        const double carried = f.planted ? f.share : 0.0;
        f.planted = false;
        f.share = 0.0;
        if (status_.mode == ControlMode::SingleSupport && carried <= 0.0) continue;
        const std::vector<int> left = usable_legs();
        if (left.empty()) { fall(why + "; no supporting limb remains"); return; }
        if (gone && !was_swing && carried > 0.6) { fall(why + " while bearing weight"); return; }
        // Try to hold on the remaining leg.
        const int keep = left.front();
        std::string limit;
        const double util = motor_.static_utilisation(keep, motor_.angles(), motor_.root(), {{keep, feet_[static_cast<std::size_t>(keep)].point, 1.0}}, &limit);
        if (util > 1.0 / config_.abort_margin) { fall(why + "; " + motor_.chain_name(keep) + " cannot hold alone (" + limit + ")"); return; }
        abandon_reach("support lost");
        feet_[static_cast<std::size_t>(keep)].planted = true;
        stance_ = keep;
        swing_ = -1;
        status_.stance_chain = keep;
        status_.swing_chain = -1;
        intent_.kind = IntentKind::Stand;
        set_mode(ControlMode::SingleSupport, why + "; balancing on " + motor_.chain_name(keep));
    }

    // ---- intent / mode transitions ---------------------------------------------
    switch (status_.mode) {
    case ControlMode::Stand:
        if (intent_.kind == IntentKind::Walk && time_ - last_plan_change_ >= config_.min_dwell) {
            std::string why;
            bool ok = usable_legs().size() == legs_.size() && legs_.size() == 2;
            if (!ok) why = "fewer than two usable legs";
            for (const int c : legs_) {
                std::string w;
                if (ok && plan_stride(c, &w) <= 0.0) { ok = false; why = w; }
            }
            if (ok) {
                // Shift onto the stronger leg first.
                stance_ = status_.leg_scale[static_cast<std::size_t>(legs_[0])] >= status_.leg_scale[static_cast<std::size_t>(legs_[1])] ? legs_[0] : legs_[1];
                swing_ = stance_ == legs_[0] ? legs_[1] : legs_[0];
                phase_ = Phase::Double;
                phase_time_ = 0.0;
                phase_duration_ = config_.double_support_time * 1.5;
                for (const int c : legs_) feet_[static_cast<std::size_t>(c)].share_from = feet_[static_cast<std::size_t>(c)].share;
                const Rotation yq = axis_angle({0, 1, 0}, yaw_);
                const Vec3 home = rotate(yq, flat(motor_.contact_rest(stance_) - motor_.root_rest()));
                root_from_ = root_des_;
                root_to_ = feet_[static_cast<std::size_t>(stance_)].point - home * (1.0 - config_.lateral_shift);
                root_to_.y = root_des_.y;
                steps_taken_ = false;
                step_stride_ = 0.0;
                set_mode(ControlMode::Walk, "walking");
            } else if (status_.reason != "walk infeasible: " + why) {
                set_mode(ControlMode::Stand, "walk infeasible: " + why);
            }
        } else if (intent_.kind == IntentKind::Reach && reach_chain_ < 0) {
            start_reach();
        }
        break;
    case ControlMode::Walk: {
        std::string why;
        bool ok = true;
        for (const int c : legs_)
            if (status_.leg_scale[static_cast<std::size_t>(c)] <= 0.0) { ok = false; (void)plan_stride(c, &why); }
        if (intent_.kind != IntentKind::Walk) set_mode(ControlMode::Stopping, "stop requested");
        else if (!ok) set_mode(ControlMode::Stopping, "walk infeasible: " + why);
        break;
    }
    case ControlMode::Reach:
        if (intent_.kind != IntentKind::Reach) {
            abandon_reach("intent changed");
            set_mode(ControlMode::Stand, "reach cancelled");
        } else {
            reach_time_ += dt;
            std::string why;
            if (changed) {
                // Re-validate the committed arm from where it is now.
                const ReachCheck chk = check_reach(reach_chain_, intent_.target, intent_.payload, config_.abort_margin);
                if (!chk.feasible) why = chk.reason;
            }
            if (why.empty() && reach_time_ > config_.reach_timeout) {
                why = "target not reached in" + fmt(" %.1f s (error %.3f m)", config_.reach_timeout, status_.reach_error);
                for (const int d : motor_.chain_dofs(reach_chain_))
                    if (motor_.dof(d).saturated) why += "; " + motor_.dof_name(d) + " saturated";
            }
            if (!why.empty()) {
                abandon_reach(why);
                status_.mode = ControlMode::Stand;
                start_reach();
            }
        }
        break;
    default:
        break;
    }

    // ---- root / feet per mode ------------------------------------------------------
    if (status_.mode == ControlMode::Walk || status_.mode == ControlMode::Stopping) {
        update_walk(dt);
    } else {
        Vec3 goal{};
        double n = 0.0;
        const Rotation yq = axis_angle({0, 1, 0}, yaw_);
        const std::vector<int> ok = usable_legs();
        for (const int c : ok) {
            Foot& f = feet_[static_cast<std::size_t>(c)];
            if (!f.planted) continue;
            const double want = status_.mode == ControlMode::SingleSupport ? (c == stance_ ? 1.0 : 0.0) : 1.0 / static_cast<double>(ok.size());
            f.share = approach(f.share, want, 2.0 * dt);
            const Vec3 home = rotate(yq, flat(motor_.contact_rest(c) - motor_.root_rest()));
            const double w = status_.mode == ControlMode::SingleSupport ? (c == stance_ ? 1.0 : 0.0) : 1.0;
            goal += (status_.mode == ControlMode::SingleSupport ? f.point : f.point - home) * w;
            n += w;
        }
        if (n > 0.0) {
            goal = goal / n;
            const Vec3 d = flat(goal - root_des_);
            const double step = std::min(length(d), 0.30 * dt);
            if (length(d) > 1e-9) root_des_ += normalized(d) * step;
        }
        root_des_.y = approach(root_des_.y, stand_height_, 0.15 * dt);
    }
    if (status_.mode == ControlMode::Falling) return;

    plan_legs();
    plan_arms(dt);
    motor_.set_yaw(yaw_);
    std::vector<MotorSupport> sup;
    double total = 0.0;
    for (const int c : legs_)
        if (feet_[static_cast<std::size_t>(c)].planted && leg_usable(c)) total += feet_[static_cast<std::size_t>(c)].share;
    for (const int c : legs_) {
        const Foot& f = feet_[static_cast<std::size_t>(c)];
        if (f.planted && leg_usable(c) && total > 0.0) sup.push_back({c, f.point, f.share / total});
    }
    motor_.set_supports(sup);
    motor_.step(dt);

    if (reach_chain_ >= 0 && status_.mode == ControlMode::Reach) {
        status_.reach_error = length(motor_.effector(reach_chain_) - intent_.target);
        reach_within_ = status_.reach_error <= config_.reach_tolerance ? reach_within_ + dt : 0.0;
        if (reach_within_ >= config_.reach_hold) {
            status_.action_result = "reached:" + motor_.chain_name(reach_chain_);
            log("reach", "reached with " + motor_.chain_name(reach_chain_) + fmt(" (error %.3f m, %.2f s)", status_.reach_error, reach_time_));
            motor_.set_payload(reach_chain_, 0.0);
            reach_chain_ = status_.reach_chain = -1;
            intent_.kind = IntentKind::Stand;
            set_mode(ControlMode::Stand, "reach complete");
        }
    }
    double sat = 0.0;
    for (int d = 0; d < static_cast<int>(motor_.dof_count()); ++d) sat += motor_.dof(d).saturated ? 1.0 : 0.0;
    if (sat > 0.0) status_.max_saturation_time += dt;
    monitor(dt);
    if (status_.mode == ControlMode::Falling) return;
    runtime_->set_pose(motor_.joint_transforms());
}

} // namespace sarx
