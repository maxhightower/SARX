#include "sarx/runtime_backend.hpp"

namespace sarx {

BackendDamageSummary AnatomyRuntimeBackend::apply_damage(const DamageCommand& command) {
    const AnatomyDamageResult r = runtime_.apply_damage(command);
    return {r.bonds_parted + r.voxels_destroyed, r.islands_created};
}

BackendSummary AnatomyRuntimeBackend::summary() const {
    BackendSummary s;
    s.elements = runtime_.body().voxel_count();
    s.islands = runtime_.islands().size();
    for (const auto& i : runtime_.islands()) {
        if (i.rig_authoritative) ++s.rig_authoritative_islands;
        s.mass += i.mass;
    }
    s.steps = runtime_.tick();
    return s;
}

BackendDamageSummary LegacyRuntimeBackend::apply_damage(const DamageCommand& command) {
    const std::size_t before = runtime_.islands().size();
    const DamageReport r = runtime_.apply_damage(command);
    const std::size_t after = runtime_.islands().size();
    return {r.broken_count(), after > before ? after - before : 0};
}

BackendSummary LegacyRuntimeBackend::summary() const {
    const RuntimeStats st = runtime_.stats();
    BackendSummary s;
    s.elements = st.particles;
    s.islands = st.islands;
    s.rig_authoritative_islands = st.rig_authoritative_islands;
    s.steps = st.steps;
    for (const auto& i : runtime_.islands()) s.mass += i.mass;
    return s;
}

} // namespace sarx
