#pragma once

// Deterministic scenario runner: one bound character, one controller, a
// timeline of intents and body-relative damage commands. Used by the tests,
// the benchmark and the frame recorder so that every acceptance case runs
// through the same code path and binary.

#include "sarx/adaptive_controller.hpp"

#include <memory>
#include <string>
#include <vector>

namespace sarx {

struct ScenarioFrame {
    std::size_t index{};
    double time{};
    std::uint64_t tick{};
    ControlMode mode{ControlMode::Stand};
    int stance{-1}, swing{-1}, reach{-1};
    Vec3 root{};
    double yaw{};
    Vec3 com{};
    double balance_margin{}, height_ratio{}, speed{}, distance{}, stride_scale{}, reach_error{};
    std::size_t replans{};
    std::size_t dynamic_voxels{}, islands{}, attached_voxels{};
    double control_ms{}, physics_ms{};
    std::vector<double> angle, target, torque, limit_positive, limit_negative, load;
    std::vector<double> chain_support, chain_motor;
    std::vector<std::string> fired;  // labels of timeline events applied this frame
};

class Scenario {
public:
    // `doc` is a scenario document (docs/sarx_1_4_schema.md); relative paths
    // resolve against `base_dir`.
    Scenario(const Json& doc, const std::string& base_dir);
    [[nodiscard]] static std::unique_ptr<Scenario> load(const std::string& path);

    [[nodiscard]] bool done() const { return frame_ >= frame_count_; }
    void advance();  // one output frame
    void run() { while (!done()) advance(); }

    [[nodiscard]] const std::string& name() const { return name_; }
    [[nodiscard]] double dt() const { return dt_; }
    [[nodiscard]] std::size_t frame_count() const { return frame_count_; }
    [[nodiscard]] const Json& document() const { return doc_; }
    [[nodiscard]] const BoundAnatomy& bound() const { return *bound_; }
    [[nodiscard]] AnatomicalRuntime& runtime() { return *runtime_; }
    [[nodiscard]] const AnatomicalRuntime& runtime() const { return *runtime_; }
    [[nodiscard]] AdaptiveController& controller() { return *controller_; }
    [[nodiscard]] const AdaptiveController& controller() const { return *controller_; }
    [[nodiscard]] const std::vector<ScenarioFrame>& frames() const { return frames_; }
    [[nodiscard]] const std::vector<AnatomyDamageResult>& damage_results() const { return damage_results_; }
    [[nodiscard]] const Vec3& reach_target() const { return reach_target_; }

    // `timing` = false leaves out the wall-clock columns (control_ms, physics_ms)
    // so that two runs can be compared byte for byte.
    [[nodiscard]] std::string tsv(bool timing = true) const;
    [[nodiscard]] Json summary() const;

    // Builds a damage command from a body-relative JSON description, using
    // the given rest->current joint transforms.
    // Predictive adaptation log: one entry per decision.
    struct Prediction {
        double time{};
        std::string chosen;
        std::vector<std::pair<std::string, double>> scores;
        double wall_ms{};
    };
    [[nodiscard]] const std::vector<Prediction>& predictions() const { return predictions_; }
    // Copy of the full simulation state that knows only the past timeline
    // (used for predictive rollouts; deterministic continuation).
    [[nodiscard]] std::unique_ptr<Scenario> rollout_copy() const;

    [[nodiscard]] static AnatomyDamage make_damage(const Json& spec, const BoundAnatomy& bound, const std::vector<JointTransform>& joints);

private:
    struct Event {
        double t{};
        std::string label;
        Json body;
        bool fired{false};
    };
    std::string name_;
    Json doc_;
    double dt_{1.0 / 60.0};
    std::size_t frame_{}, frame_count_{};
    std::shared_ptr<const BoundAnatomy> bound_;  // immutable; shared with rollout copies
    std::unique_ptr<AnatomicalRuntime> runtime_;
    std::unique_ptr<AdaptiveController> controller_;
    std::vector<Event> events_;
    std::vector<ScenarioFrame> frames_;
    std::vector<AnatomyDamageResult> damage_results_;
    std::vector<JointTransform> last_pose_;
    Vec3 reach_target_{};
    std::vector<Prediction> predictions_;
    bool rollout_{false};  // this instance is a rollout copy: no future events, no nested prediction

    Scenario() = default;
    void predict();
};

} // namespace sarx
