// Uses only the installed-style public headers: the legacy (Townward-era)
// CharacterRuntime calls and the unified anatomical runtime behind the same
// thin backend contract.

#include "sarx/adaptive_controller.hpp"
#include "sarx/character_runtime.hpp"
#include "sarx/runtime_backend.hpp"

#include <cstdio>

int main(int argc, char** argv) {
    using namespace sarx;

    // 1. Legacy calls, unchanged.
    HumanoidRuntime legacy = build_humanoid_runtime();
    LegacyRuntimeBackend legacy_backend(legacy.runtime);
    legacy_backend.step(1.0 / 60.0);
    std::printf("%s: %zu regions\n", legacy_backend.backend_name(), legacy_backend.anatomy().size());

    if (argc < 2) return 0;

    // 2. Unified runtime: rig + anatomy schema -> voxel body -> capability -> controller.
    const AnatomySchema schema = load_anatomy_schema(argv[1]);
    const BoundAnatomy bound = bind_rig_anatomy(load_schema_rig(schema), schema);
    AnatomicalRuntime runtime(bound);
    AnatomyRuntimeBackend backend(runtime);
    AdaptiveController controller(bound, runtime);
    Intent walk;
    walk.kind = IntentKind::Walk;
    controller.set_intent(walk);
    for (int frame = 0; frame < 120; ++frame) {
        controller.update(1.0 / 60.0);
        backend.step(1.0 / 60.0);
    }
    std::printf("%s: %zu voxels, mode %s, walked %.2f m, %zu actuators\n", backend.backend_name(), runtime.body().voxel_count(),
                control_mode_name(controller.status().mode), controller.status().distance, controller.capability().actuators.size());
    return controller.status().distance > 0.3 ? 0 : 1;
}
