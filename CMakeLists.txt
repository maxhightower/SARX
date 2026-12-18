cmake_minimum_required(VERSION 3.20)
project(SARX VERSION 0.6.0 LANGUAGES CXX)

option(SARX_BUILD_TESTS "Build SARX tests" ON)
option(SARX_BUILD_TOOLS "Build SARX demo/evidence executables" ON)

add_library(sarx
    src/body.cpp
    src/damage.cpp
    src/broad_phase.cpp
    src/volume.cpp
    src/adaptive.cpp
    src/soa.cpp
    src/debug_render.cpp
    src/humanoid.cpp
    src/gltf_character.cpp
    src/character_render.cpp
    src/voxel_character.cpp
    src/motion_viability.cpp
    src/motion_recovery.cpp
    src/action_capability.cpp
    src/action_substitution.cpp
    src/animation_authority.cpp
    src/authored_root_motion.cpp
    src/detached_articulation.cpp
    src/character_runtime.cpp
    src/anatomical_humanoid.cpp
    src/voxel_skin.cpp
    src/anatomy.cpp
    src/anatomy_articulation.cpp
    src/anatomy_render.cpp
    src/json.cpp
    src/rig_asset.cpp
    src/rig_binding.cpp
    src/anatomical_runtime.cpp
    src/runtime_backend.cpp
    src/capability.cpp
    src/motor.cpp
    src/adaptive_controller.cpp
    src/recovery.cpp
    src/scenario.cpp
)

target_include_directories(sarx
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)

target_compile_features(sarx PUBLIC cxx_std_20)

if (MSVC)
    target_compile_options(sarx PRIVATE /W4 /permissive-)
else()
    target_compile_options(sarx PRIVATE -Wall -Wextra -Wpedantic)
    # The anatomy solver never inspects errno; this lets sqrt/cbrt inline.
    set_source_files_properties(src/anatomy.cpp PROPERTIES COMPILE_OPTIONS -fno-math-errno)
endif()

if (SARX_BUILD_TOOLS)
    add_executable(sarx_severance_demo
        tools/sarx_severance_demo.cpp
    )
    target_link_libraries(sarx_severance_demo PRIVATE sarx)
    target_compile_features(sarx_severance_demo PRIVATE cxx_std_20)

    add_executable(sarx_humanoid_demo
        tools/sarx_humanoid_demo.cpp
    )
    target_link_libraries(sarx_humanoid_demo PRIVATE sarx)
    target_compile_features(sarx_humanoid_demo PRIVATE cxx_std_20)

    add_executable(sarx_character_demo
        tools/sarx_character_demo.cpp
    )
    target_link_libraries(sarx_character_demo PRIVATE sarx)
    target_compile_features(sarx_character_demo PRIVATE cxx_std_20)

    add_executable(sarx_character_severance_demo
        tools/sarx_character_severance_demo.cpp
    )
    target_link_libraries(sarx_character_severance_demo PRIVATE sarx)
    target_compile_features(sarx_character_severance_demo PRIVATE cxx_std_20)

    add_executable(sarx_character_head_severance_demo
        tools/sarx_character_head_severance_demo.cpp
    )
    target_link_libraries(sarx_character_head_severance_demo PRIVATE sarx)
    target_compile_features(sarx_character_head_severance_demo PRIVATE cxx_std_20)

    add_executable(sarx_character_voxel_demo
        tools/sarx_character_voxel_demo.cpp
    )
    target_link_libraries(sarx_character_voxel_demo PRIVATE sarx)
    target_compile_features(sarx_character_voxel_demo PRIVATE cxx_std_20)

    add_executable(sarx_character_voxel_thigh_demo
        tools/sarx_character_voxel_thigh_demo.cpp
    )
    target_link_libraries(sarx_character_voxel_thigh_demo PRIVATE sarx)
    target_compile_features(sarx_character_voxel_thigh_demo PRIVATE cxx_std_20)

    add_executable(sarx_character_voxel_foot_injury_demo
        tools/sarx_character_voxel_foot_injury_demo.cpp
    )
    target_link_libraries(sarx_character_voxel_foot_injury_demo PRIVATE sarx)
    target_compile_features(sarx_character_voxel_foot_injury_demo PRIVATE cxx_std_20)
    add_executable(sarx_anatomy_demo
        tools/sarx_anatomy_demo.cpp
    )
    target_link_libraries(sarx_anatomy_demo PRIVATE sarx)
    target_compile_features(sarx_anatomy_demo PRIVATE cxx_std_20)

    add_executable(sarx_anatomy_bench
        tools/sarx_anatomy_bench.cpp
    )
    target_link_libraries(sarx_anatomy_bench PRIVATE sarx)
    target_compile_features(sarx_anatomy_bench PRIVATE cxx_std_20)

    add_executable(sarx_runtime_bench tools/sarx_runtime_bench.cpp)
    target_link_libraries(sarx_runtime_bench PRIVATE sarx)
    target_compile_features(sarx_runtime_bench PRIVATE cxx_std_20)
    target_compile_definitions(sarx_runtime_bench PRIVATE SARX_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_executable(sarx_joint_diag tools/sarx_joint_diag.cpp)
    target_link_libraries(sarx_joint_diag PRIVATE sarx)
    target_compile_features(sarx_joint_diag PRIVATE cxx_std_20)

    add_executable(sarx_unified
        tools/sarx_unified.cpp
    )
    target_link_libraries(sarx_unified PRIVATE sarx)
    target_compile_features(sarx_unified PRIVATE cxx_std_20)

    add_executable(sarx_character_action_audit
        tools/sarx_character_action_audit.cpp
    )
    target_link_libraries(sarx_character_action_audit PRIVATE sarx)
    target_compile_features(sarx_character_action_audit PRIVATE cxx_std_20)

    add_executable(sarx_character_voxel_arm_loss_attack_demo
        tools/sarx_character_voxel_arm_loss_attack_demo.cpp
    )
    target_link_libraries(sarx_character_voxel_arm_loss_attack_demo PRIVATE sarx)
    target_compile_features(sarx_character_voxel_arm_loss_attack_demo PRIVATE cxx_std_20)
endif()

if (SARX_BUILD_TESTS)
    enable_testing()

    add_executable(sarx_tests
        tests/test_main.cpp
    )
    target_link_libraries(sarx_tests PRIVATE sarx)
    target_compile_features(sarx_tests PRIVATE cxx_std_20)

    add_test(NAME sarx_tests COMMAND sarx_tests)

    add_executable(sarx_runtime_tests
        tests/test_character_runtime.cpp
    )
    target_link_libraries(sarx_runtime_tests PRIVATE sarx)
    target_compile_features(sarx_runtime_tests PRIVATE cxx_std_20)

    add_test(NAME sarx_runtime_tests COMMAND sarx_runtime_tests)

    add_executable(sarx_anatomical_skin_tests
        tests/test_anatomical_skin.cpp
    )
    target_link_libraries(sarx_anatomical_skin_tests PRIVATE sarx)
    target_compile_definitions(sarx_anatomical_skin_tests PRIVATE
        SARX_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets")
    target_compile_features(sarx_anatomical_skin_tests PRIVATE cxx_std_20)

    add_test(NAME sarx_anatomical_skin_tests COMMAND sarx_anatomical_skin_tests)

    add_executable(sarx_anatomy_tests
        tests/test_anatomy.cpp
    )
    target_link_libraries(sarx_anatomy_tests PRIVATE sarx)
    target_compile_features(sarx_anatomy_tests PRIVATE cxx_std_20)
    add_test(NAME sarx_anatomy_tests COMMAND sarx_anatomy_tests)

    # SARX-1..4 unified runtime gates (library-only; run in consumer builds).
    foreach(SARX_UNIFIED_TEST unified_runtime rig_binding capability articulation resolution recovery)
        add_executable(sarx_${SARX_UNIFIED_TEST}_tests
            tests/test_${SARX_UNIFIED_TEST}.cpp
        )
        target_link_libraries(sarx_${SARX_UNIFIED_TEST}_tests PRIVATE sarx)
        target_compile_definitions(sarx_${SARX_UNIFIED_TEST}_tests PRIVATE
            SARX_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
        target_compile_features(sarx_${SARX_UNIFIED_TEST}_tests PRIVATE cxx_std_20)
        add_test(NAME sarx_${SARX_UNIFIED_TEST}_tests COMMAND sarx_${SARX_UNIFIED_TEST}_tests)
    endforeach()
    set_tests_properties(sarx_articulation_tests PROPERTIES TIMEOUT 1800)
    # SARX-4 acceptance matrix: one binary, one CTest entry per gate group.
    add_executable(sarx_adaptive_tests tests/test_adaptive.cpp)
    target_link_libraries(sarx_adaptive_tests PRIVATE sarx)
    target_compile_definitions(sarx_adaptive_tests PRIVATE SARX_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    target_compile_features(sarx_adaptive_tests PRIVATE cxx_std_20)
    foreach(SARX_S4_GROUP A B C D E F G H P)
        add_test(NAME sarx_s4_${SARX_S4_GROUP} COMMAND sarx_adaptive_tests ${SARX_S4_GROUP})
        set_tests_properties(sarx_s4_${SARX_S4_GROUP} PROPERTIES TIMEOUT 900)
    endforeach()
    # Open gate, reported on its own line: see docs/sarx_1_4_acceptance.md (S2-B).
    add_test(NAME sarx_s2b_skin_error_gate COMMAND sarx_rig_binding_tests --skin-gate)


    if (SARX_BUILD_TOOLS)
        add_test(
            NAME sarx_anatomy_demo_smoke
            COMMAND sarx_anatomy_demo
                --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_anatomy_frames
                --frames 40
                --every 20
                --width 320
                --height 180
        )

        add_test(
            NAME sarx_demo_smoke
            COMMAND sarx_severance_demo
                --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_demo_frames
                --frames 5
                --cut-frame 2
        )

        add_test(
            NAME sarx_humanoid_demo_smoke
            COMMAND sarx_humanoid_demo
                --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_humanoid_frames
                --frames 5
                --cut-frame 2
        )

        if (
            EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb"
            AND
            EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb"
        )
            add_test(
                NAME sarx_real_character_walk_smoke
                COMMAND sarx_character_demo
                    --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                    --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                    --clip Walk
                    --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_real_character_frames
                    --frames 3
                    --fps 30
            )

            add_test(
                NAME sarx_real_character_severance_smoke
                COMMAND sarx_character_severance_demo
                    --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                    --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                    --clip Walk
                    --detach-root upperarm_r
                    --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_real_severance_frames
                    --frames 5
                    --cut-frame 2
                    --fps 30
            )

            add_test(
                NAME sarx_real_character_left_arm_severance_smoke
                COMMAND sarx_character_severance_demo
                    --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                    --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                    --clip Walk
                    --detach-root upperarm_l
                    --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_real_left_arm_severance_frames
                    --frames 5
                    --cut-frame 2
                    --fps 30
            )

            add_test(
                NAME sarx_real_character_head_severance_smoke
                COMMAND sarx_character_head_severance_demo
                    --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                    --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                    --clip Walk
                    --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_real_head_severance_frames
                    --frames 5
                    --cut-frame 2
                    --fps 30
            )

            # M2-E1 attack-substitution gates on the real Quaternius voxel
            # character (shortened; the media workflow renders 120 frames).
            foreach(SARX_E1_INJURY whole-arm hand)
                add_test(
                    NAME sarx_m2e1_${SARX_E1_INJURY}_substitution
                    COMMAND sarx_character_voxel_arm_loss_attack_demo
                        --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                        --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                        --injury ${SARX_E1_INJURY}
                        --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_m2e1_${SARX_E1_INJURY}_frames
                        --frames 40
                        --fps 30
                        --voxel-size 0.045
                        --require-damage
                        --require-detachment
                        --require-substitution
                        --require-contact
                        --require-authority
                        --require-isolation
                        --require-continuity
                )
            endforeach()

            add_test(
                NAME sarx_real_character_voxel_smoke
                COMMAND sarx_character_voxel_demo
                    --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                    --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                    --clip Walk
                    --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_real_voxel_frames
                    --frames 5
                    --damage-frame 1
                    --fps 30
                    --voxel-size 0.045
                    --require-damage
                    --require-detachment
                    --require-anatomical-isolation
                    --require-walk-viability
                    --require-stable-camera
            )

            add_test(
                NAME sarx_real_character_voxel_thigh_smoke
                COMMAND sarx_character_voxel_thigh_demo
                    --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                    --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                    --clip Walk
                    --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_real_voxel_thigh_frames
                    --frames 6
                    --cut-frame 1
                    --fps 30
                    --voxel-size 0.045
                    --require-damage
                    --require-detachment
                    --require-walk-invalidation
                    --require-anatomical-isolation
                    --require-stable-camera
                    --require-articulated-leg
            )

            add_test(
                NAME sarx_real_character_all_clips
                COMMAND sarx_character_demo
                    --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                    --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                    --clip Walk
                    --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_real_character_validation
                    --frames 1
                    --fps 30
                    --validate-all-clips
            )

            foreach(SARX_DETACH_ROOT
                upperarm_l
                upperarm_r
                Head
                lowerarm_r
                thigh_l
                calf_r
            )
                add_test(
                    NAME sarx_real_branch_${SARX_DETACH_ROOT}
                    COMMAND sarx_character_severance_demo
                        --character ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/character.glb
                        --animations ${CMAKE_CURRENT_SOURCE_DIR}/assets/quaternius/animations.glb
                        --clip Walk
                        --detach-root ${SARX_DETACH_ROOT}
                        --output ${CMAKE_CURRENT_BINARY_DIR}/sarx_branch_${SARX_DETACH_ROOT}
                        --frames 5
                        --cut-frame 2
                        --fps 30
                        --validate-branch-only
                )
            endforeach()
        endif()
    endif()
endif()
