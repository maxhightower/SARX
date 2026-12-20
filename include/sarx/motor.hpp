#pragma once

// Torque-limited articulated motor model (SARX-3).
//
// The animation layer does not write poses any more: it writes DOF *targets*.
// Each DOF is a second-order system driven by a PD + load-feedforward motor
// whose torque is clamped, per direction, to the budget the capability model
// derived from the surviving anatomy:
//
//   I * theta'' = tau_motor + tau_load - c * theta'
//   tau_motor   = clamp(Kp (target - theta) - Kd theta' - tau_load,
//                       -tau_avail(-), +tau_avail(+))
//
// tau_load is the gravity moment of the attached distal mass (plus payload)
// and, for a chain bearing weight on a planted contact, the moment of the
// ground reaction about the joint (vertical component = weight share, line
// of action through the centre of mass, inside a friction cone). The root (pelvis) is not animated either:
// it is solved from the planted contacts and the *realised* joint angles, so
// a stance leg that cannot produce its load torque visibly yields.
//
// Stated abstractions (not claims): joints are decoupled (configuration
// independent inertia, no Coriolis coupling); the trunk is held upright by
// the root solve while at least one contact bears load (quasi-static balance
// is judged separately by the controller from the COM and support region);
// DOFs whose actuators are Unknown at this resolution are passive (no motor
// torque): contact-conforming in a loaded chain, neutral otherwise.

#include "sarx/capability.hpp"

#include <string>
#include <vector>

namespace sarx {

struct MotorConfig {
    double substep{1.0 / 240.0};
    double natural_frequency{26.0};  // rad/s, PD bandwidth
    double damping_ratio{1.0};
    double viscous{0.02};            // fraction of critical, passive joint damping
    double min_inertia{0.02};        // kg m^2 floor (numerical)
    double passive_rate{6.0};        // rad/s slew of passive DOFs
    Vec3 gravity{0.0, -9.81, 0.0};
    double ground_height{0.0};
    double friction{0.6};            // ground reaction cone
};

struct MotorDofState {
    double angle{};
    double velocity{};
    double target{};
    double torque{};      // applied motor torque (after clamping)
    double demand{};      // unclamped motor torque request
    double load{};        // external load torque about the DOF
    double limit_positive{};
    double limit_negative{};
    double inertia{};
    bool saturated{false};
    bool passive{false};  // Unknown actuators: no motor authority
    bool flail{false};    // no bony lever: unconstrained and unactuated
};

struct MotorSupport {
    int chain{-1};
    Vec3 point{};     // planted world position of the chain's contact point
    double share{1};  // fraction of body weight carried
};

struct MotorRoot {
    Vec3 position{};  // current position of the root joint's rest point
    double yaw{};     // radians about +Y
};

class MotorSkeleton {
public:
    MotorSkeleton() = default;
    MotorSkeleton(const BoundAnatomy& bound, const CapabilityModel& model, const AnatomicalRuntime& rest, MotorConfig config = {});

    // Capability (torque budgets) and attached mass distribution.
    void set_capability(const CapabilitySnapshot& snapshot, const AnatomicalRuntime& runtime);
    void set_target(int dof, double angle);
    void set_supports(std::vector<MotorSupport> supports) { supports_ = std::move(supports); }
    void set_payload(int chain, double mass_kg);
    void set_yaw(double yaw) { root_.yaw = yaw; }
    void snap(const std::vector<double>& angles);  // initialisation only
    void step(double dt);

    [[nodiscard]] std::size_t dof_count() const { return dofs_.size(); }
    [[nodiscard]] const MotorDofState& dof(int i) const { return state_[static_cast<std::size_t>(i)]; }
    [[nodiscard]] const std::string& dof_name(int i) const { return dofs_[static_cast<std::size_t>(i)].name; }
    [[nodiscard]] int find_dof(const std::string& name) const;
    // Motors off (after the rig has been released): no torque is applied or reported.
    void relax();
    [[nodiscard]] double dof_min(int i) const { return dofs_[static_cast<std::size_t>(i)].min_angle; }
    [[nodiscard]] double dof_max(int i) const { return dofs_[static_cast<std::size_t>(i)].max_angle; }
    [[nodiscard]] const std::vector<int>& chain_dofs(int chain) const { return chains_[static_cast<std::size_t>(chain)].dofs; }
    [[nodiscard]] std::size_t chain_count() const { return chains_.size(); }
    [[nodiscard]] const std::string& chain_name(int chain) const { return chains_[static_cast<std::size_t>(chain)].name; }
    [[nodiscard]] const std::string& chain_type(int chain) const { return chains_[static_cast<std::size_t>(chain)].type; }
    [[nodiscard]] const std::string& chain_side(int chain) const { return chains_[static_cast<std::size_t>(chain)].side; }
    [[nodiscard]] const MotorRoot& root() const { return root_; }
    [[nodiscard]] const std::vector<MotorSupport>& supports() const { return supports_; }
    [[nodiscard]] std::vector<double> angles() const;
    [[nodiscard]] double total_mass() const { return total_mass_; }
    [[nodiscard]] Vec3 root_rest() const { return root_rest_; }
    [[nodiscard]] Vec3 dof_axis(int i) const { return dofs_[static_cast<std::size_t>(i)].axis; }
    [[nodiscard]] Vec3 contact_rest(int chain) const { return chains_[static_cast<std::size_t>(chain)].contact_rest; }
    [[nodiscard]] int chain_effector_joint(int chain) const { return chains_[static_cast<std::size_t>(chain)].effector_joint; }
    [[nodiscard]] double payload(int chain) const { return chains_[static_cast<std::size_t>(chain)].payload; }

    // ---- kinematics (pure functions of the given angles/root) -------------
    // Rest->current transform of every rig joint.
    [[nodiscard]] std::vector<JointTransform> joint_transforms() const { return joint_transforms(angles(), root_); }
    [[nodiscard]] std::vector<JointTransform> joint_transforms(const std::vector<double>& angles, const MotorRoot& root) const;
    // World position of a chain's effector joint / ground contact point.
    [[nodiscard]] Vec3 effector(int chain) const { return effector(chain, angles(), root_); }
    [[nodiscard]] Vec3 effector(int chain, const std::vector<double>& angles, const MotorRoot& root) const;
    [[nodiscard]] Vec3 contact(int chain) const { return contact(chain, angles(), root_); }
    [[nodiscard]] Vec3 contact(int chain, const std::vector<double>& angles, const MotorRoot& root) const;
    // First articulation pivot of the chain (shoulder / hip), world.
    [[nodiscard]] Vec3 chain_base(int chain, const std::vector<double>& angles, const MotorRoot& root) const;
    [[nodiscard]] Vec3 center_of_mass() const { return center_of_mass(angles(), root_); }
    [[nodiscard]] Vec3 center_of_mass(const std::vector<double>& angles, const MotorRoot& root) const;
    // Root position that puts `chain`'s contact point on `planted`.
    [[nodiscard]] Vec3 root_for_contact(int chain, const Vec3& planted, const std::vector<double>& angles, double yaw) const;

    // ---- statics ------------------------------------------------------------
    // External load torque on every DOF for a pose and support set.
    [[nodiscard]] std::vector<double> load_torques(const std::vector<double>& angles, const MotorRoot& root,
                                                   const std::vector<MotorSupport>& supports) const;
    // Largest ratio |required holding torque| / available over the chain's
    // actuated DOFs for a static pose (> 1 means the pose cannot be held).
    // Returns +inf when a needed direction has zero budget.
    [[nodiscard]] double static_utilisation(int chain, const std::vector<double>& angles, const MotorRoot& root,
                                            const std::vector<MotorSupport>& supports, std::string* limiting = nullptr) const;

    // ---- inverse kinematics --------------------------------------------------
    struct IkSettings {
        int max_iterations{24};
        double tolerance{0.005};  // metres
        double damping{0.05};
        double max_step{0.25};    // radians per iteration and DOF
    };
    struct IkResult {
        bool converged{false};
        int iterations{};
        double error{};  // metres
    };
    // Damped least squares on the chain's actuated DOFs (`use_contact`
    // selects the ground contact point instead of the effector joint).
    // `angles` is the warm start and receives the solution; DOF limits are
    // enforced every iteration. Twist DOFs listed in `frozen` are left alone.
    IkResult solve_ik(int chain, const Vec3& target, const MotorRoot& root, std::vector<double>& angles, bool use_contact,
                      const IkSettings& settings, const std::vector<int>& frozen = {}) const;

private:
    struct Dof {
        std::string name;
        int joint{-1};
        Vec3 axis{};
        double min_angle{}, max_angle{};
        int chain{-1};
    };
    struct Chain {
        std::string name, type, side;
        std::vector<int> dofs;
        int effector_joint{-1};
        int base_joint{-1};
        Vec3 effector_rest{}, contact_rest{}, base_rest{};
        double payload{};
    };
    struct Pose {
        std::vector<Rotation> q;
        std::vector<Vec3> t;
        std::vector<Rotation> pre;  // per DOF: frame its axis is expressed in
    };
    void forward(const std::vector<double>& angles, const MotorRoot& root, Pose& pose) const;
    void integrate(double h);

    MotorConfig config_{};
    std::vector<Dof> dofs_;
    std::vector<MotorDofState> state_;
    std::vector<Chain> chains_;
    std::vector<int> joint_parent_;
    std::vector<Vec3> joint_pivot_;
    std::vector<std::vector<int>> joint_dofs_;
    std::vector<std::vector<int>> dof_subtree_;  // rig joints moved by a DOF
    std::vector<std::vector<int>> joint_subtree_dofs_;
    int root_joint_{-1};
    Vec3 root_rest_{};
    std::vector<double> segment_mass_;
    std::vector<Vec3> segment_com_;
    double total_mass_{};
    MotorRoot root_{};
    std::vector<MotorSupport> supports_;
    mutable Pose scratch_;
};

} // namespace sarx
