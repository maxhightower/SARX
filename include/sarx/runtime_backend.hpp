#pragma once

// Thin backend contract (SARX-1).
//
// Exactly one physical backend owns a live entity. The canonical backend is
// sarx::AnatomicalRuntime (layered VGS voxel body); the XPBD/tet reference
// sarx::CharacterRuntime remains available as the legacy backend. This
// contract is the subset of semantics both expose, so consumer code and tests
// can drive either without knowing which one is behind it: legacy world-space
// damage commands, stepping, island/authority counts and a complete
// anatomical availability list for the motion planners.

#include "sarx/anatomical_runtime.hpp"
#include "sarx/character_runtime.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace sarx {

struct BackendSummary {
    std::size_t elements{};       // particles (legacy) or voxels (anatomy)
    std::size_t islands{};
    std::size_t rig_authoritative_islands{};
    std::uint64_t steps{};
    double mass{};
};

struct BackendDamageSummary {
    std::size_t broken{};
    std::size_t islands_created{};
};

class RuntimeBackend {
public:
    virtual ~RuntimeBackend() = default;
    [[nodiscard]] virtual const char* backend_name() const = 0;
    virtual void step(double dt) = 0;
    virtual BackendDamageSummary apply_damage(const DamageCommand& command) = 0;
    [[nodiscard]] virtual BackendSummary summary() const = 0;
    // Every registered region, always (absent regions are Unknown downstream).
    [[nodiscard]] virtual std::vector<AnatomicalAvailability> anatomy() const = 0;
};

class AnatomyRuntimeBackend final : public RuntimeBackend {
public:
    explicit AnatomyRuntimeBackend(AnatomicalRuntime& runtime) : runtime_(runtime) {}
    [[nodiscard]] const char* backend_name() const override { return "anatomy-vgs"; }
    void step(double dt) override { runtime_.step(dt); }
    BackendDamageSummary apply_damage(const DamageCommand& command) override;
    [[nodiscard]] BackendSummary summary() const override;
    [[nodiscard]] std::vector<AnatomicalAvailability> anatomy() const override { return runtime_.anatomy_availability(); }

private:
    AnatomicalRuntime& runtime_;
};

class LegacyRuntimeBackend final : public RuntimeBackend {
public:
    explicit LegacyRuntimeBackend(CharacterRuntime& runtime) : runtime_(runtime) {}
    [[nodiscard]] const char* backend_name() const override { return "legacy-xpbd"; }
    void step(double dt) override { runtime_.step(dt); }
    BackendDamageSummary apply_damage(const DamageCommand& command) override;
    [[nodiscard]] BackendSummary summary() const override;
    [[nodiscard]] std::vector<AnatomicalAvailability> anatomy() const override { return runtime_.rig_anatomy(); }

private:
    CharacterRuntime& runtime_;
};

} // namespace sarx
