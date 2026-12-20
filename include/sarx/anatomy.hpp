#pragma once

// Layered anatomical voxel body (V0.5).
//
// Physical model: every voxel owns eight corner particles held in shape by a
// Gram-Schmidt voxel (VGS) constraint, and neighbouring voxels are joined by
// breakable zero-rest-length face bonds between coincident corners. This is the
// constraint layout of McGraw (MIG 2024) with the vertex-coincident face
// constraints described by Lin (Purdue M.S. thesis 2025, Algorithm 2 and
// section 3.6). Because a voxel owns its corners, all VGS constraints are
// mutually independent and all face bonds along one axis are mutually
// independent, so one solver iteration is exactly four conflict-free parallel
// passes (voxels, +X bonds, +Y bonds, +Z bonds).
//
// SARX additions on top of that layout (not claimed by the cited work):
//  - tissue layers (skin, fat, muscle, bone, marrow, organs) with per-tissue
//    stiffness, bond hit points, tear strain and ballistic resistance,
//  - persistent partial bond damage, so a blade that runs out of energy lodges
//    and a later stroke continues the same wound,
//  - energy-ordered blade sweeps and energy-ordered ballistic penetration that
//    report an exit state for the surrounding world,
//  - skinned rig targets applied as compliant per-tissue "tone", with rig
//    authority removed from any component that loses the root.

#include "sarx/math.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace sarx {

enum class Tissue : std::uint8_t {
    Skin,
    Fat,
    Muscle,
    Tendon,
    Bone,
    Marrow,
    Brain,
    Heart,
    Lung,
    Liver,
    Gut,
    Count
};

inline constexpr std::size_t kTissueCount =
    static_cast<std::size_t>(Tissue::Count);

[[nodiscard]] const char* tissue_name(Tissue tissue);

struct Rgb8 {
    std::uint8_t r{};
    std::uint8_t g{};
    std::uint8_t b{};
};

struct TissueProperties {
    // Mass density (kg/m^3).
    float density{1050.0f};

    // Fraction of the way each voxel's corners move toward the converged VGS
    // goal shape per projection, in (0, 1]. Lin 2025 (Alg. 2) instead relaxes
    // the Gram-Schmidt, edge-length and volume steps separately (alpha, beta,
    // delta); in SARX testing that split is not contractive for resting
    // contact stacks at low iteration counts, whereas a single blend toward a
    // fully projected goal is (standard PBD stiffness).
    float shape_stiffness{0.6f};

    // Position-projection stiffness of face bonds in [0, 1].
    float bond_stiffness{1.0f};

    // Bond hit points against a sharp edge (Joules to part one bond).
    float cut_hp{2.0f};

    // Corner separation, in voxel edge lengths, above which a bond is
    // overloaded. Overload drains bond HP over a few substeps (so impact
    // transients do not shatter tissue); 3x this separation parts it at once.
    float tear_strain{0.6f};

    // Energy a projectile spends to destroy one voxel of this tissue,
    // normalised to a 2 cm voxel and scaled by voxel area.
    float ballistic_cost{15.0f};

    // Fraction of the rig target applied per substep. Bone is effectively
    // rigidly driven; soft tissue gets secondary motion.
    float rig_tone{0.05f};

    Rgb8 color{200, 120, 110};
};

using TissueTable = std::array<TissueProperties, kTissueCount>;

[[nodiscard]] TissueTable default_tissue_table();

// Affine rest->current transform for one rig joint.
struct JointTransform {
    // Column-major 3x3 rotation/scale.
    std::array<double, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};
    Vec3 t{};

    [[nodiscard]] Vec3 apply(const Vec3& p) const {
        return {
            m[0] * p.x + m[3] * p.y + m[6] * p.z + t.x,
            m[1] * p.x + m[4] * p.y + m[7] * p.z + t.y,
            m[2] * p.x + m[5] * p.y + m[8] * p.z + t.z
        };
    }
};

inline constexpr std::uint16_t kNoJoint = 0xFFFFu;

// Voxelised anatomy before simulation state exists. Voxels are addressed on a
// regular grid; only occupied cells are listed.
struct AnatomyVoxelDesc {
    std::array<std::int32_t, 3> cell{};
    Tissue tissue{Tissue::Muscle};
    std::array<std::uint16_t, 4> joints{kNoJoint, kNoJoint, kNoJoint, kNoJoint};
    std::array<float, 4> weights{0, 0, 0, 0};
    // Multiplier on the tissue tear strain (e.g. slack skin over joints).
    float tear_scale{1.0f};
    // Voxels with different non-zero groups are never bonded (separate limbs
    // that merely touch in the rest pose, e.g. the inner thighs). 0 = any.
    std::uint8_t bond_group{0};
};

// Passive range of one rotational degree of freedom of a joint relative to
// its parent joint's bone (radians about `axis`, given in the rest frame).
struct AnatomyJointLimit {
    std::uint16_t joint{kNoJoint};
    Vec3 axis{1.0, 0.0, 0.0};
    double lo{-0.5};
    double hi{0.5};
};

struct AnatomyDesc {
    // Optional skeleton description (SARX-4R1). When `joint_parents` is given
    // the body is *articulated*: bone fragments of parent/child joints are
    // coupled by ball joints at the child's rest pivot, soft tissue takes its
    // stress-free shape from the current skeleton (rig or physical), and
    // `joint_limits` bound passive motion. Without it the V0.5 lattice
    // behaviour is unchanged.
    std::vector<int> joint_parents;
    std::vector<Vec3> joint_rest_positions;
    std::vector<AnatomyJointLimit> joint_limits;
    // Swing allowed (radians) for articulated joints with no authored limit.
    double default_joint_swing{0.45};
    Vec3 origin{};
    double voxel_size{0.02};
    std::vector<AnatomyVoxelDesc> voxels;
    std::vector<std::string> joint_names;
    // Joints whose bone voxels confer rig authority on their component.
    std::vector<std::uint16_t> root_joints;
};

struct AnatomyStepConfig {
    int substeps{4};
    // Upper bound for adaptive substepping: the step count rises so that no
    // dynamic voxel moves more than half a voxel per substep (CFL-style).
    int max_substeps{12};
    int iterations{2};
    Vec3 gravity{0.0, -9.81, 0.0};
    double ground_height{0.0};
    double ground_friction{0.6};
    // Per-substep velocity retention (1 = no damping).
    double velocity_retention{0.999};
    // Fraction of each voxel's internal (corner-relative) velocity removed per
    // substep (Mueller et al. 2007, section 3.5, applied per voxel). Damps
    // high-frequency VGS/contact modes without damping bulk motion.
    double deformation_damping{0.3};
    bool enable_tearing{true};
    bool enable_rig{true};
    // Worker threads for the conflict-free solver passes (0 = hardware
    // concurrency, 1 = serial). Results are bit-identical for any value.
    unsigned threads{0};
    // A free island sleeps (zero cost until damage or a grab touches it) once
    // 97% of its voxels have stayed below this speed (m/s) for `sleep_frames`
    // consecutive frames. 0 disables sleeping.
    double sleep_speed{0.08};
    int sleep_frames{45};
    // Voxel-voxel contact between different connected components (severed
    // parts landing on the body, limbs piling up).
    bool enable_component_contacts{true};
    // Rigid shape matching of each intact bone fragment (0 disables).
    double bone_rigidity{1.0};
    // Translational ball joints between bone fragments that share an intact
    // articulation. The unified runtime turns these off for rig-posed bodies:
    // see docs/sarx_1_4_architecture.md ("Known solver limits").
    bool bone_joints{true};
    // Diagnostic only (SARX-4R1): run the pre-4R translational joint solve so
    // the original defect stays reproducible. Never use in a runtime.
    bool legacy_bone_joints{false};
    /// Articulated bodies: a voxel that starts a substep below the ground
    /// (an animated foot authored through the floor, then released) is
    /// brought out at no more than this speed instead of in one substep.
    double max_depenetration_speed{0.5};
    /// Articulated bodies: fraction of the strain rate along each live bond
    /// removed per substep (axial Kelvin-Voigt damping between voxel centres;
    /// central, so linear and angular momentum are untouched).
    double strain_damping{0.5};
    /// Articulated bodies: fraction of the relative angular velocity of the
    /// two segments of each pivot joint removed per substep (passive joint
    /// damping; a central couple, so momentum is unchanged).
    double joint_damping{0.1};
    // Stacking mass scaling (Macklin et al. 2014, section 5.2): while solving,
    // inverse mass is multiplied by exp(k * height above ground) so load paths
    // to the ground converge in few iterations. 0 disables.
    double stack_mass_scaling{3.0};
};

// Simulation residency. Hybrid keeps intact rig-authoritative voxels kinematic
// (driven by linear-blend skinning, zero solver cost) and simulates only voxels
// activated by damage, grabs, or loss of rig authority. Dynamic simulates all.
enum class AnatomySimMode : std::uint8_t {
    Hybrid,
    Dynamic
};

struct BladePose {
    Vec3 hilt{};
    Vec3 tip{};
};

// A blade moving through a sequence of poses within one frame. Consecutive
// poses form bilinear swept patches. Bonds are processed in the order the edge
// reaches them, and each consumes energy; when energy runs out the blade lodges.
struct BladeStroke {
    std::vector<BladePose> poses;
    double energy{60.0};
    // 1 = razor sharp, lower = heavier/duller edge (bond cost / sharpness).
    double sharpness{1.0};
    // Separation applied across a parted bond (fraction of voxel size).
    double wedge{0.15};
    // Fraction of spent energy transferred as momentum along the swing.
    double momentum_transfer{0.25};
    double duration{1.0 / 60.0};
};

struct BladeResult {
    std::size_t bonds_crossed{};
    std::size_t bonds_parted{};
    std::size_t bonds_damaged{};
    double energy_spent{};
    bool lodged{false};
    // Sweep progress in [0, poses-1] where the blade stopped (or ended).
    double stop_parameter{};
    Vec3 stop_point{};
    Tissue stopped_in{Tissue::Skin};
    std::array<std::size_t, kTissueCount> parted_by_tissue{};
};

struct BulletShot {
    Vec3 origin{};
    Vec3 direction{0.0, 0.0, -1.0};
    double speed{370.0};
    double mass{0.008};
    double radius{0.0045};
    double max_distance{50.0};
};

struct AnatomyDebris {
    Vec3 position{};
    Vec3 velocity{};
    Tissue tissue{Tissue::Muscle};
};

struct BulletResult {
    bool entered{false};
    bool exited{false};
    bool lodged{false};
    Vec3 entry{};
    Vec3 exit_point{};
    Vec3 exit_velocity{};
    double energy_in{};
    double energy_out{};
    std::size_t voxels_destroyed{};
    std::size_t bonds_broken{};
    std::array<std::size_t, kTissueCount> destroyed_by_tissue{};
    std::vector<AnatomyDebris> debris;
};

struct TearEvent {
    std::size_t bond{};
    Vec3 position{};
    Tissue tissue{};
};

struct AnatomyComponent {
    std::vector<std::uint32_t> voxels;
    bool rig_authoritative{false};
    double mass{};
    Vec3 linear_momentum{};
};

struct AnatomyStats {
    std::size_t voxels{};
    std::size_t live_voxels{};
    std::size_t particles{};
    std::size_t bonds{};
    std::size_t live_bonds{};
    std::array<std::size_t, kTissueCount> voxels_by_tissue{};
};

// Grab handle: pulls every live voxel inside a sphere toward a moving target.
struct AnatomyGrab {
    std::vector<std::uint32_t> voxels;
    std::vector<Vec3> offsets;
    Vec3 target{};
    double stiffness{0.5};
    bool active{true};
};

// Mechanical bookkeeping over the simulated (non-kinematic) part of a body,
// for solver diagnostics (SARX-4R1). Energies in joules, SI units throughout.
struct AnatomyMechanics {
    std::size_t dynamic_voxels{};
    double mass{};
    Vec3 com{};
    Vec3 linear_momentum{};
    Vec3 angular_momentum{};   // about `com`
    double kinetic{};
    double potential{};        // -m g . x
    double bond_gap_proxy{};   // sum over live bonds of mean squared corner gap (m^2)
    double max_speed{};
    double max_joint_gap{};    // worst bone-joint anchor separation (m)
    double lowest{};           // lowest corner height (m)
    bool finite{true};
};

class AnatomyBody {
public:
    AnatomyBody() = default;
    AnatomyBody(const AnatomyDesc& desc, const TissueTable& tissues = default_tissue_table());

    // ---- rig ----------------------------------------------------------
    // Set rest->current transforms for every joint named in the description.
    void set_pose(const std::vector<JointTransform>& joints);
    [[nodiscard]] std::size_t joint_count() const { return joint_names_.size(); }
    [[nodiscard]] const std::vector<std::string>& joint_names() const { return joint_names_; }
    // Snap all particles to the current rig targets (teleport; zero velocity).
    void snap_to_pose();
    // Remove all rig authority (e.g. on death).
    void release_rig();
    // SARX-4R6: whole-rig release is temporary. Gives rig authority back to
    // the voxels that held it at release and are still in the largest
    // root-bone component (detached branches never regain it), with the
    // current pose (set_pose first). Each re-driven voxel starts where the
    // physics left it and blends into its skinned target over `blend_time`
    // seconds (no pose snap). Voxels that were simulated at release (wounds)
    // stay simulated.
    void reacquire_rig(double blend_time);
    // Restarts the re-acquisition blend against the current pose (after the
    // caller has adjusted it, e.g. fitted it to the ground).
    void rebase_reacquire_blend(double blend_time);
    [[nodiscard]] double min_rig_target_y() const;         // lowest corner of all rig-driven targets
    [[nodiscard]] Vec3 rig_target_center_of_mass() const;  // mass-weighted rig targets
    [[nodiscard]] double largest_component_max_speed();    // settle test after a fall
    [[nodiscard]] int joint_parent(std::size_t j) const { return j < joint_parent_.size() ? joint_parent_[j] : -1; }
    [[nodiscard]] Vec3 joint_rest_position(std::size_t j) const { return j < joint_rest_.size() ? joint_rest_[j] : Vec3{}; }
    [[nodiscard]] double reacquire_blend_remaining() const { return blend_left_; }
    // True when the last step() took the sleep fast path (every live voxel asleep).
    [[nodiscard]] bool last_step_slept() const { return last_step_slept_; }

    // ---- residency ------------------------------------------------------
    void set_sim_mode(AnatomySimMode mode);
    [[nodiscard]] AnatomySimMode sim_mode() const { return mode_; }
    // Promote every live voxel within `radius` of `center` to dynamic.
    std::size_t activate_sphere(const Vec3& center, double radius);
    // Radius promoted around every damage event (metres).
    void set_activation_halo(double radius) { activation_halo_ = radius; }
    [[nodiscard]] bool voxel_dynamic(std::uint32_t v) const { return kinematic_[v] == 0; }
    [[nodiscard]] bool voxel_asleep(std::uint32_t v) const { return kinematic_[v] == 2; }
    [[nodiscard]] std::size_t dynamic_voxel_count() const;

    // ---- simulation ---------------------------------------------------
    void step(double dt, const AnatomyStepConfig& config = {});

    std::size_t add_grab(const Vec3& center, double radius, double stiffness = 0.5);
    void set_grab_target(std::size_t grab, const Vec3& target);
    void release_grab(std::size_t grab);

    // ---- damage -------------------------------------------------------
    [[nodiscard]] BladeResult apply_blade(const BladeStroke& stroke);
    [[nodiscard]] BulletResult apply_bullet(const BulletShot& shot);
    // Sweep strain and tear overstretched bonds (also done inside step()).
    std::size_t tear_overstretched();

    // ---- topology -----------------------------------------------------
    [[nodiscard]] const std::vector<AnatomyComponent>& components();
    [[nodiscard]] std::size_t component_of(std::uint32_t voxel);

    // ---- queries ------------------------------------------------------
    [[nodiscard]] AnatomyStats stats() const;
    [[nodiscard]] std::size_t voxel_count() const { return tissue_.size(); }
    [[nodiscard]] bool voxel_alive(std::uint32_t v) const { return alive_[v] != 0; }
    [[nodiscard]] Tissue voxel_tissue(std::uint32_t v) const { return tissue_[v]; }
    [[nodiscard]] std::array<std::int32_t, 3> voxel_cell(std::uint32_t v) const;
    [[nodiscard]] Vec3 voxel_center(std::uint32_t v) const;
    [[nodiscard]] Vec3 voxel_rest_center(std::uint32_t v) const;
    [[nodiscard]] Vec3 voxel_velocity(std::uint32_t v) const;
    [[nodiscard]] Vec3 corner(std::uint32_t v, int c) const;
    [[nodiscard]] double voxel_size() const { return h_; }
    [[nodiscard]] Vec3 total_linear_momentum() const;
    [[nodiscard]] double total_mass() const;

    // Neighbour voxel across face `axis` (0..2) in direction `dir` (0 = -, 1 = +),
    // or UINT32_MAX when absent.
    [[nodiscard]] std::uint32_t neighbor(std::uint32_t v, int axis, int dir) const;
    // Bond across the same face, or SIZE_MAX when none exists.
    [[nodiscard]] std::size_t bond_across(std::uint32_t v, int axis, int dir) const;
    [[nodiscard]] bool bond_active(std::size_t bond) const { return bond_active_[bond] != 0; }
    [[nodiscard]] float bond_hp(std::size_t bond) const { return bond_hp_[bond]; }
    [[nodiscard]] float bond_max_hp(std::size_t bond) const { return bond_max_hp_[bond]; }
    [[nodiscard]] std::size_t bond_count() const { return bond_a_.size(); }
    [[nodiscard]] std::uint32_t bond_voxel_a(std::size_t b) const { return bond_a_[b]; }
    [[nodiscard]] std::uint32_t bond_voxel_b(std::size_t b) const { return bond_b_[b]; }
    [[nodiscard]] int bond_axis(std::size_t b) const { return bond_axis_[b]; }
    // True when the face has been parted at least once (wound surface).
    [[nodiscard]] bool face_wounded(std::uint32_t v, int axis, int dir) const;

    [[nodiscard]] const std::vector<TearEvent>& recent_tears() const { return recent_tears_; }
    [[nodiscard]] int last_substeps() const { return last_substeps_; }
    [[nodiscard]] const TissueTable& tissues() const { return tissues_; }

    // ---- unified-runtime hooks (SARX-1) -----------------------------------
    // These expose state the runtime needs and three explicit, one-way
    // mutations. None of them can restore a bond, a voxel or rig authority.
    [[nodiscard]] const std::array<std::uint16_t, 4>& voxel_joints(std::uint32_t v) const { return joints_[v]; }
    [[nodiscard]] const std::array<float, 4>& voxel_weights(std::uint32_t v) const { return weights_[v]; }
    // Joint with the largest skin weight (kNoJoint when unbound).
    [[nodiscard]] std::uint16_t voxel_primary_joint(std::uint32_t v) const;
    [[nodiscard]] double voxel_mass(std::uint32_t v) const { return 1.0 / voxel_inv_mass_[v]; }
    [[nodiscard]] bool voxel_rig_enabled(std::uint32_t v) const { return rig_enabled_[v] != 0; }
    // Centre and mean corner velocity in one pass (same values as voxel_center / voxel_velocity).
    void voxel_center_velocity(std::uint32_t v, Vec3& center, Vec3& velocity) const;
    [[nodiscard]] Vec3 voxel_target(std::uint32_t v) const { return {target_x_[v], target_y_[v], target_z_[v]}; }
    // Incremented whenever a bond parts or a voxel dies.
    [[nodiscard]] std::uint64_t topology_revision() const { return topology_revision_; }
    // Spend `joules` of sharp-edge energy on one bond. HP loss persists;
    // returns true when the bond parted. Activates the surrounding tissue.
    bool damage_bond(std::size_t bond, double joules);
    // Remove one voxel (all its bonds part).
    void destroy_voxel(std::uint32_t v);
    // Withdraw rig drive from the listed voxels; they become simulated and
    // never regain rig authority.
    void revoke_rig(const std::vector<std::uint32_t>& voxels);
    void apply_voxel_impulse(std::uint32_t v, const Vec3& impulse);
    [[nodiscard]] bool rig_released() const { return rig_released_; }
    [[nodiscard]] const std::vector<std::uint16_t>& root_joints() const { return root_joints_; }

    // Solver diagnostics (read-only). `observer` runs after every substep.
    [[nodiscard]] AnatomyMechanics mechanics(const Vec3& gravity = {0.0, -9.81, 0.0}) const;
    void set_substep_observer(std::function<void(int)> observer) { substep_observer_ = std::move(observer); }
    [[nodiscard]] bool articulated() const { return articulated_; }
    // Largest distance (m) of any simulated bone voxel from the rigid placement
    // of its fragment: 0 for perfectly rigid bone.
    [[nodiscard]] double bone_shape_error() const;
    // Worst current ball-joint anchor separation (m), evaluated on demand.
    [[nodiscard]] double bone_joint_gap() const;
    // Largest passive-range violation of any joint at the last substep (radians).
    [[nodiscard]] double joint_limit_excess() const { return last_limit_excess_; }
    // Physical rest->world transform of rig joint `j` on the rig-authoritative
    // (or, after release, the root) skeleton; false when no live bone carries it.
    [[nodiscard]] bool physical_joint_transform(std::uint16_t j, JointTransform& out);
    /// Physical skeleton for overlays: per live articulation the parent
    /// fragment centre, the joint anchor carried by the parent, the anchor
    /// carried by the child, and the child fragment centre (world space).
    struct SkeletonLink { Vec3 parent_centre, parent_anchor, child_anchor, child_centre; bool pivot; };
    [[nodiscard]] std::vector<SkeletonLink> skeleton_links();
    void debug_bond_stats(std::FILE* out) const;
    void set_joint_trace(std::FILE* f) { joint_trace_ = f; }
    [[nodiscard]] std::size_t bone_fragment_count() const { return bone_clusters_.size(); }
    [[nodiscard]] std::size_t bone_joint_count() const { return bone_joints_.size(); }

    // Order-independent digest of all particle positions and topology flags.
    [[nodiscard]] std::uint64_t state_hash() const;

private:
    void build_bonds();
    void compute_rig_targets();
    void solve_vgs(std::size_t begin, std::size_t end);
    void solve_bond_axis(int axis, std::size_t begin, std::size_t end);
    void compact_active();
    std::size_t tear_active_bonds();
    void apply_rig(double fraction);
    void apply_grabs();
    void collide_ground(const AnatomyStepConfig& config, bool skip_rigid_bone = false);
    void break_bond(std::size_t bond);
    void kill_voxel(std::uint32_t v);
    void mark_topology_dirty() { topology_dirty_ = true; }
    void rebuild_components();
    void add_voxel_velocity(std::uint32_t v, const Vec3& dv);
    void drive_kinematic(double dt);
    void update_sleep(const AnatomyStepConfig& config);
    void solve_component_contacts();
    void rebuild_bone_clusters();
    void solve_bone_clusters(float stiffness);
    [[nodiscard]] float effective_inv_mass(std::uint32_t v) const {
        return kinematic_[v] ? 0.0f : voxel_inv_mass_[v];
    }
    void offset_voxel(std::uint32_t v, const Vec3& dx);

    TissueTable tissues_{};
    Vec3 origin_{};
    double h_{0.02};
    float r_{0.01f};

    // Grid lookup.
    std::array<std::int32_t, 3> grid_min_{};
    std::array<std::int32_t, 3> grid_dim_{};
    std::vector<std::uint32_t> grid_;

    // Per voxel.
    std::vector<std::array<std::int32_t, 3>> cell_;
    std::vector<Tissue> tissue_;
    std::vector<std::uint8_t> alive_;
    std::vector<std::uint8_t> rig_enabled_;
    std::vector<std::array<std::uint16_t, 4>> joints_;
    std::vector<std::array<float, 4>> weights_;
    std::vector<float> tear_scale_;
    std::vector<std::uint8_t> bond_group_;
    std::vector<float> rest_cx_, rest_cy_, rest_cz_;
    std::vector<float> target_x_, target_y_, target_z_;
    // Blended (LBS) 3x3 per voxel for corner targets, column-major.
    std::vector<std::array<float, 9>> target_m_;
    // 0 = simulated, 1 = rig-driven kinematic, 2 = asleep (frozen free island).
    std::vector<std::uint8_t> kinematic_;
    // Consecutive calm frames per free island, keyed by its lowest voxel id.
    std::unordered_map<std::uint32_t, int> island_calm_;
    AnatomySimMode mode_{AnatomySimMode::Hybrid};
    double activation_halo_{0.08};
    std::vector<float> voxel_inv_mass_;
    // Six face slots per voxel: bond index or UINT32_MAX.
    std::vector<std::array<std::uint32_t, 6>> face_bond_;
    std::vector<std::uint8_t> face_wounds_;

    // Per particle (8 per voxel, corner bit0 = +x, bit1 = +y, bit2 = +z).
    std::vector<float> px_, py_, pz_;
    std::vector<float> ox_, oy_, oz_;
    std::vector<float> vx_, vy_, vz_;

    // Bonds, stored grouped by axis so each axis range is one parallel pass.
    std::vector<std::uint32_t> bond_a_, bond_b_;
    std::vector<std::uint8_t> bond_axis_;
    std::vector<std::uint8_t> bond_active_;
    std::vector<float> bond_hp_, bond_max_hp_, bond_stiffness_, bond_tear_;
    std::array<std::size_t, 4> axis_begin_{};

    // Rig.
    std::vector<std::string> joint_names_;
    std::vector<std::uint16_t> root_joints_;
    std::vector<JointTransform> pose_;
    bool rig_released_{false};
    std::vector<std::uint8_t> rig_at_release_, kinematic_at_release_;
    std::vector<float> blend_ox_, blend_oy_, blend_oz_;  // per particle, decaying offset after reacquire_rig
    double blend_left_{0.0}, blend_total_{0.0};
    unsigned pool_threads_{0};
    bool last_step_slept_{false};

    std::vector<AnatomyGrab> grabs_;

    // Stream-compacted work lists rebuilt each step (Lin 2025, section 3.8).
    std::vector<std::uint32_t> dyn_voxels_;
    std::array<std::vector<std::uint32_t>, 3> dyn_bonds_;

    bool topology_dirty_{true};
    std::uint64_t topology_revision_{0};
    std::vector<AnatomyComponent> components_;
    std::vector<std::uint32_t> component_of_;

    // Bone fragments: bone voxels of one joint connected by intact bone bonds.
    struct BoneCluster {
        std::vector<std::uint32_t> voxels;
        std::vector<Vec3> rest_offsets;
        std::array<double, 4> q{0, 0, 0, 1};  // warm-started rotation (x, y, z, w)
        Vec3 rest_com{};
        Vec3 com{};
        std::array<double, 9> R{1, 0, 0, 0, 1, 0, 0, 0, 1};
        double inv_mass{0.0};
        bool kinematic{false};
        bool grounded{false};
        bool warm{false};  // q holds a rotation estimate for the current motion
        std::uint16_t joint{kNoJoint};
        std::array<double, 9> inv_inertia_rest{};  // about rest_com, rest axes
        bool pinned{false};  // some voxel is still rig-driven (immovable)
        // Segment = fragment + released tissue following it (voxel, skin weight).
        std::vector<std::pair<std::uint32_t, float>> followers;
        Vec3 seg_rest_com{};
        double seg_inv_mass{0.0};
        std::array<double, 9> seg_inv_inertia_rest{};
    };
    // Ball joint between two bone fragments that still share an intact
    // articulation (bone-bone bond across different rig joints).
    struct BoneJoint {
        std::uint32_t a{};
        std::uint32_t b{};
        Vec3 rest_anchor{};
        // Anchor offset (in fragment a's frame) at the pose where the joint
        // first entered the dynamic solver. The rest anchor is an average of
        // lattice bonds and does not sit exactly on the rig's pivot, so a
        // posed joint starts with a gap; the joint preserves that gap instead
        // of closing it in one substep.
        Vec3 bias{};
        bool calibrated{false};
        std::uint32_t key_a{}, key_b{};  // lowest voxel of each fragment
        bool pivot{false};          // rest_anchor is the rig pivot of `child`
        std::uint16_t child{kNoJoint};  // rig joint whose limits apply (b relative to a when !flip)
        bool flip{false};           // true when fragment a belongs to the child joint
    };
    std::vector<BoneCluster> bone_clusters_;
    std::vector<BoneJoint> bone_joints_;
    void solve_bone_joints();
    float ground_height_{0.0f};
    float stack_k_{0.0f};
    std::vector<float> solve_w_;
    void refresh_solve_weights();
    bool bone_clusters_dirty_{true};

    std::vector<TearEvent> recent_tears_;
    int last_substeps_{0};
    std::function<void(int)> substep_observer_;
    double last_joint_gap_{0.0};
    std::FILE* joint_trace_{nullptr};
    std::vector<std::uint8_t> bond_articular_;

    // ---- articulated bodies (SARX-4R1) ------------------------------------
    bool articulated_{false};
    std::vector<int> joint_parent_;
    std::vector<Vec3> joint_rest_;
    std::vector<AnatomyJointLimit> joint_limits_;
    double default_swing_{0.45};
    // Frame used for the stress-free corner offsets of each voxel (9 floats).
    std::vector<std::array<float, 9>> skin_f_;
    // Per voxel slot: index into eff_ (-1 = live rig pose).
    std::vector<std::array<std::int32_t, 4>> skin_src_;
    struct EffEntry {
        bool soft{false};
        std::uint32_t ref{};       // cluster or soft-frame index
        std::uint16_t joint{};
        std::int32_t origin{-1};   // entry this one continued from (rebuild only)
        JointTransform rel{};      // joint frame relative to the reference frame
        JointTransform E{};        // current effective rest->world transform
    };
    std::vector<EffEntry> eff_;
    struct SoftFrame {
        std::vector<std::uint32_t> voxels;
        std::array<double, 4> q{0, 0, 0, 1};
        Vec3 ref_com{};
        JointTransform X{};
    };
    std::vector<SoftFrame> soft_frames_;
    std::vector<float> soft_ref_x_, soft_ref_y_, soft_ref_z_;
    std::vector<std::uint8_t> soft_ref_set_;
    std::vector<std::uint8_t> ground_hit_;
    struct ContactPair { std::uint32_t a, b; float nx, ny, nz; };
    std::vector<ContactPair> contact_pairs_;  // island-island contacts of this substep (articulated)
    std::vector<float> cvx_, cvy_, cvz_, ccx_, ccy_, ccz_;  // per-voxel centre velocity/position scratch
    std::vector<std::uint8_t> rigid_bone_;  // voxel of a multi-voxel bone fragment (rigid contact)
    std::vector<float> ground_floor_;  // per-voxel contact plane this substep (bounded depenetration)
    std::vector<std::uint32_t> bone_piece_;   // authored bone piece of each hard voxel (rest lattice)
    std::vector<std::uint8_t> bond_lattice_;  // 1 = plain lattice bond (untied frames)
    bool skin_sources_dirty_{true};
    bool config_bone_rigidity_off_{false};
    void rebuild_skin_sources();
    void update_skin_frames();
    void seed_cluster_frame(BoneCluster& c);
    bool ground_contact_rigid(BoneCluster& c, double mu);
    void damp_joint_velocities(double beta);
    void move_cluster(BoneCluster& c, const Vec3& dx, const Vec3& dtheta);
    void solve_bone_joints_rigid();
    [[nodiscard]] Vec3 limit_excess(const BoneJoint& j) const;
    void solve_joint_limits();
    double last_limit_excess_{0.0};
    [[nodiscard]] JointTransform cluster_transform(const BoneCluster& c) const;
    bool diag_skip_articular_{false};
    bool diag_zero_gap_{false};
    bool joints_solved_{true};
};

// ---- builders ---------------------------------------------------------------

struct HumanoidAnatomySpec {
    double voxel_size{0.02};
    // Skin and subcutaneous fat thickness in metres.
    double skin_thickness{0.012};
    double fat_thickness{0.015};
    bool ribs{true};
    bool organs{true};
};

// Procedural adult humanoid (~1.8 m) with skeleton, rib cage, skull, spine,
// brain, heart, lungs, liver and gut, wrapped in muscle, fat and skin.
// Joint 0 is the pelvis root.
[[nodiscard]] AnatomyDesc build_humanoid_anatomy(const HumanoidAnatomySpec& spec = {});

// Joint rest positions for the procedural humanoid (index-aligned with
// AnatomyDesc::joint_names), for animation helpers.
[[nodiscard]] std::vector<Vec3> humanoid_anatomy_joint_rest_positions();
[[nodiscard]] std::vector<int> humanoid_anatomy_joint_parents();

// Simple procedural animation over the humanoid skeleton: `walk_phase` in
// radians drives arm/leg swing; `root_offset` translates the whole rig.
[[nodiscard]] std::vector<JointTransform> humanoid_anatomy_pose(
    double walk_phase,
    double swing_amount,
    const Vec3& root_offset = {});

// Rotation helper (axis must be normalised).
[[nodiscard]] JointTransform rotation_about(const Vec3& pivot, const Vec3& axis, double angle);
[[nodiscard]] JointTransform compose(const JointTransform& outer, const JointTransform& inner);

} // namespace sarx
