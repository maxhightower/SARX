#pragma once

// Procedural, capability-driven motion controller (SARX-4).
//
// Intent (stand / walk / reach) -> plan from the *current* capability
// snapshot -> DOF targets -> torque-limited motors -> rest->current joint
// transforms for the anatomical runtime. Nothing here is keyed on an injury
// name: plans are chosen by static torque feasibility of candidate postures
// against the budgets the capability model derived from surviving tissue,
// and are re-derived whenever the anatomy revision changes.
//
// All thresholds live in ControllerConfig and were fixed before the SARX-4
// acceptance runs (see docs/sarx_1_4_acceptance.md).

#include "sarx/motor.hpp"

#include <string>
#include <vector>

namespace sarx {

enum class ControlMode : std::uint8_t { Stand, Walk, Stopping, Reach, SingleSupport, Falling, Down, Recovering };
[[nodiscard]] const char* control_mode_name(ControlMode m);

enum class IntentKind : std::uint8_t { Stand, Walk, Reach };

struct Intent {
    IntentKind kind{IntentKind::Stand};
    double speed_scale{1.0};  // walk: fraction of the nominal gait
    double turn_rate{0.0};    // walk: rad/s about +Y
    Vec3 target{};            // reach: world position
    std::string arm;          // reach: preferred arm chain ("" = nearest)
    double payload{0.0};      // reach: kg carried in the reaching hand
};

struct ControllerConfig {
    // false = ablation: plan as if the body were intact (no adaptation).
    bool adapt{true};
    // Nominal gait.
    double step_length{0.36};        // m, foot-to-foot at touchdown
    double single_support_time{0.46};
    double double_support_time{0.32};
    double heel_margin{0.02};
    // SARX-4R6 fall recovery: after the body settles on the ground the
    // controller assesses whether it can get up and, if so, re-acquires the
    // rig and plays a gather (lying -> squat) and rise (squat -> stand).
    bool recover{true};
    double settle_speed{0.15};       // m/s, fastest voxel of the main body
    double settle_hold{0.5};         // s below settle_speed before assessing
    double settle_timeout{6.0};      // s after the fall; not settled by then = stay down
    double gather_time{1.6};         // s
    double rise_time{1.4};           // s
    double reacquire_blend{0.35};    // s, physical -> skinned blend at re-acquisition
    std::vector<double> squat_depths{0.45, 0.35, 0.25, 0.18, 0.12};  // crouch as a fraction of leg reach, deepest first
    double max_foot_tilt{0.15};      // rad, foot pitch allowed in the squat (sole stays on the ground)
    std::vector<double> recover_weak_shares{0.5, 0.35, 0.2};  // body-weight share tried on the weaker leg
        bool predictive{true};           // short-horizon candidate rollouts after a damage replan (needs an owner that runs them)
    double predict_horizon{3.0};     // s simulated per candidate        // m, root kept this far ahead of the stance heel after weight transfer
    double clearance{0.06};          // m swing apex
    double lateral_shift{0.45};      // 1 = pelvis fully over the stance foot
    double stand_crouch{0.012};      // m
    double crouch_margin{0.008};     // m extra knee flexion at full stride
    std::vector<double> stride_scales{1.0, 0.8, 0.6, 0.45, 0.3, 0.18};
    double arm_swing{0.30};          // rad at nominal stride
    // Feasibility margins (hysteresis): commit needs utilisation <=
    // 1 / commit_margin, an action already under way aborts above 1 / abort_margin.
    double commit_margin{1.15};
    double abort_margin{1.0};
    double min_dwell{0.25};          // s between plan changes
    // Reach.
    double reach_tolerance{0.03};    // m
    double reach_speed{0.6};         // m/s of the hand goal
    double reach_hold{0.4};          // s within tolerance to count as reached
    double reach_timeout{3.5};       // s per attempt
    double reach_extent{0.97};       // usable fraction of the chain length
    // Balance / fall.
    // Support = convex hull of the planted soles (footprint of the contact
    // regions). COM this far outside it ...
    double balance_margin{-0.05};    // m
    double balance_time{0.20};       // ... for this long -> fall
    double collapse_height{0.78};    // fraction of the standing root height
    double fall_settle_time{2.5};    // s of passive dynamics before Down
    MotorSkeleton::IkSettings leg_ik{24, 0.004, 0.04, 0.25};
    MotorSkeleton::IkSettings arm_ik{32, 0.008, 0.06, 0.20};
};

struct ControllerEvent {
    double time{};
    std::uint64_t tick{};
    std::string kind;    // replan | mode | reach | gait | fall
    std::string detail;
};

struct ControllerStatus {
    ControlMode mode{ControlMode::Stand};
    std::string reason;         // why the current mode / plan was chosen
    std::string action_result;  // last finished action: "", reached:<arm>, failed:<why>
    int stance_chain{-1};
    int swing_chain{-1};
    int reach_chain{-1};
    double stride_scale{1.0};   // of the current step
    std::vector<double> leg_scale;  // per chain (legs), planned stride scale when stance
    double reach_error{};       // m
    double balance_margin{};    // m (>= 0: COM inside support)
    double root_height_ratio{1.0};
    double speed{};             // m/s realised root speed (filtered)
    double distance{};          // m travelled by the root
    double foot_slip{};         // m accumulated planted-contact drift
    double max_saturation_time{};
    std::size_t replans{};
};

class AdaptiveController {
public:
    AdaptiveController(const BoundAnatomy& bound, AnatomicalRuntime& runtime, ControllerConfig config = {},
                       CapabilityThresholds thresholds = {}, MotorConfig motor = {});

    void set_intent(const Intent& intent);
    // External knock-down (a shove): the controller gives up balance, the rig is
    // released and the given velocity change is applied to the whole body.
    void knockdown(const std::string& reason, const Vec3& velocity_change);
    // Plans, advances the motors by dt and writes the pose target into the
    // runtime (call runtime.step(dt) afterwards).
    void update(double dt);

    [[nodiscard]] const ControllerStatus& status() const { return status_; }
    [[nodiscard]] const std::vector<ControllerEvent>& events() const { return events_; }
    [[nodiscard]] const CapabilitySnapshot& capability() const { return snapshot_; }
    [[nodiscard]] const CapabilityModel& model() const { return model_; }
    [[nodiscard]] const MotorSkeleton& motor() const { return motor_; }
    [[nodiscard]] const ControllerConfig& config() const { return config_; }
    [[nodiscard]] const Intent& intent() const { return intent_; }
    [[nodiscard]] double time() const { return time_; }
    // Static feasibility of reaching `target` with `chain` right now.
    struct ReachCheck {
        bool feasible{false};
        std::string reason;
        double distance{};
        double utilisation{};
        double ik_error{};
        std::vector<double> solution;
    };
    [[nodiscard]] ReachCheck check_reach(int chain, const Vec3& target, double payload, double margin) const;
    // Planned stride scale with `chain` as the stance leg (0 = cannot bear).
    [[nodiscard]] double plan_stride(int chain, std::string* why = nullptr, double* stiffness = nullptr) const;

    // ---- predictive adaptation (SARX-4R5) ---------------------------------
    // After a damage replan the reactive plan is only a static estimate. The
    // owner of the simulation (Scenario) may evaluate a small set of gait
    // candidates by short-horizon rollouts on copies of the full state and
    // commit the best one with apply_candidate().
    struct GaitCandidate {
        std::string label;
        std::vector<double> leg_scale;  // per chain index (legs only)
        std::vector<double> leg_stiff;
        bool stop{false};               // come to a stand instead of walking on
    };
    [[nodiscard]] bool prediction_pending() const { return predict_pending_; }
    // Planted-foot drift beyond half the shortest sole length = support lost.
    [[nodiscard]] double support_drift_limit() const;
    [[nodiscard]] std::vector<GaitCandidate> gait_candidates() const;
    void apply_candidate(const GaitCandidate& c, const std::string& detail);
    void clear_prediction() { predict_pending_ = false; }
    // Fall recovery state (Down -> Recovering -> Stand, or stays Down with a reason).
    [[nodiscard]] bool recovery_decided() const { return recovery_decided_; }
    [[nodiscard]] const std::string& recovery_outcome() const { return recovery_outcome_; }
    // Re-points a copied controller at the copies of its body and binding.
    void rebind(const BoundAnatomy& bound, AnatomicalRuntime& runtime) { bound_ = &bound; runtime_ = &runtime; }

private:
    struct Foot {
        bool planted{true};
        Vec3 point{};
        double yaw{};
        double share{0.5};
        double share_from{0.5};
    };
    struct Sole { double min_x{}, max_x{}, min_z{}, max_z{}; };  // rest footprint about the contact point
    enum class Phase : std::uint8_t { Double, Single };

    void refresh_capability(bool force);
    void log(const std::string& kind, const std::string& detail);
    void set_mode(ControlMode mode, const std::string& reason);
    void fall(const std::string& reason);
    [[nodiscard]] bool leg_usable(int chain) const;
    [[nodiscard]] bool leg_bearing(int chain) const;
    [[nodiscard]] std::vector<int> usable_legs() const;
    [[nodiscard]] double crouch_for(double stride, double k = 1.0) const;
    [[nodiscard]] MotorRoot desired_root() const;
    void plan_legs();
    void plan_arms(double dt);
    void update_walk(double dt);
    void begin_step(int swing, bool closing);
    [[nodiscard]] double turn_gain() const;
    void step_targets(double stride, double previous, Vec3& swing_to, Vec3& root_to) const;
    void retarget_step();
    void start_reach();
    void abandon_reach(const std::string& why);
    void monitor(double dt);
    [[nodiscard]] int twist_dof(int chain) const;

    const BoundAnatomy* bound_{};
    AnatomicalRuntime* runtime_{};
    ControllerConfig config_{};
    CapabilityModel model_;
    MotorSkeleton motor_;
    CapabilitySnapshot snapshot_;
    std::uint64_t seen_revision_{~std::uint64_t{0}};
    Intent intent_{};
    ControllerStatus status_{};
    std::vector<ControllerEvent> events_;
    double time_{};

    std::vector<int> legs_, arms_;
    std::vector<Sole> soles_;
    bool predict_pending_{false};
    // ---- recovery (src/recovery.cpp) ----
    struct Recovery {
        int phase{0};  // 1 gather, 2 rise
        double t{};
        std::vector<JointTransform> start;  // measured, rest->current
        std::vector<JointTransform> squat;  // motor squat pose at `squat_root`
        std::vector<double> squat_angles;
        MotorRoot squat_root;
        Vec3 com{};                          // measured centre of mass (horizontal kept)
        Vec3 shift0{};                       // ground/COM fit of the measured pose (phased in)
        Vec3 shift{};                        // ground/COM shift applied to the squat pose at the end of gather
        std::vector<Vec3> feet;
        double yaw{};
        double depth{};
    };
    Recovery rec_;
    bool recovery_decided_{false};
    std::string recovery_outcome_;
    double down_time_{}, settled_time_{};
    std::vector<int> joint_order_;
    void update_down(double dt);
    bool assess_recovery(std::string& why);
    void update_recovery(double dt);
    bool level_foot_ik(int chain, const Vec3& foot, const MotorRoot& root, std::vector<double>& angles, double* tilt = nullptr) const;
    [[nodiscard]] std::vector<JointTransform> gather_pose(double u) const;
    [[nodiscard]] std::vector<JointTransform> ground_fit(std::vector<JointTransform> pose, Vec3* shift_out);
    std::vector<Foot> feet_;            // per chain index (unused for arms)
    std::vector<double> plan_;          // planned DOF angles (IK warm start)
    std::vector<double> neutral_;
    std::vector<int> arm_swing_dof_;
    std::vector<double> arm_swing_sign_;
    std::vector<double> leg_stiff_;     // per chain: knee flexion reserve factor (1 nominal, 0 stiff)
    Vec3 root_des_{};                   // desired root position
    double yaw_{};
    double stand_height_{};
    double nominal_height_{};
    double leg_length_{};
    double stance_width_{};
    // Walk state.
    Phase phase_{Phase::Double};
    double phase_time_{};
    double phase_duration_{};
    int stance_{-1}, swing_{-1};
    Vec3 swing_from_{}, swing_to_{};
    Vec3 root_from_{}, root_to_{};
    double step_stride_{};              // metres of the step in progress
    bool closing_step_{false};
    bool first_step_{false};
    double previous_stride_{};
    bool steps_taken_{false};
    double gait_cycle_{};               // radians, for arm swing
    // Reach state.
    int reach_chain_{-1};
    Vec3 reach_goal_{}, reach_from_{};
    double reach_time_{}, reach_within_{};
    std::vector<int> reach_tried_;
    // Monitors.
    double outside_time_{};
    double fall_time_{};
    double last_plan_change_{-1e9};
    Vec3 last_root_{};
};

} // namespace sarx
