include(FetchContent)

FetchContent_Declare(
    Catch2
    SYSTEM
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.8.1
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(Catch2)

# Catch2's default feature level can be lower than the project's C++20; build
# the library and tests with the same standard so feature-gated symbols like
# StringMaker<std::string_view> agree across the boundary.
target_compile_features(Catch2 PUBLIC cxx_std_20)
target_compile_features(Catch2WithMain PUBLIC cxx_std_20)

if(VECTORS_ENABLE_SANITIZERS)
    # Sanitized objects must link against sanitized runtime libraries; otherwise
    # clang-cl/lld-link rejects the link with a /failifmismatch annotate_string error.
    vectors_apply_sanitizers(Catch2)
    vectors_apply_sanitizers(Catch2WithMain)
endif()

list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")

set(VECTORS_TOOL_TEST_SOURCES)
if(VECTORS_BUILD_TOOLS)
    list(APPEND VECTORS_TOOL_TEST_SOURCES unit/tools/snapshot_io_test.cpp)
endif()

add_executable(
    vectors_tests
    unit/smoke_test.cpp
    unit/math/real_test.cpp
    unit/math/vec2_test.cpp
    unit/math/rot2_test.cpp
    unit/math/transform2_test.cpp
    unit/math/aabb2_test.cpp
    unit/math/vec3_test.cpp
    unit/core/handle_test.cpp
    unit/collision/shapes_test.cpp
    unit/collision/mass_properties_test.cpp
    unit/collision/broadphase_test.cpp
    unit/collision/narrowphase_test.cpp
    unit/collision/collision_filter_test.cpp
    unit/collision/shapes3d_test.cpp
    unit/collision/mass_properties3d_test.cpp
    unit/collision/broadphase3_test.cpp
    unit/collision/narrowphase3d_test.cpp
    unit/dynamics/material_test.cpp
    unit/dynamics/world_test.cpp
    unit/dynamics/joint_test.cpp
    unit/dynamics/joint_solver_test.cpp
    unit/dynamics/world_events_sleep_test.cpp
    unit/dynamics/world_queries_test.cpp
    scenarios/dynamics_scenario_test.cpp
    scenarios/world_features_scenario_test.cpp
    scenarios/robustness_scenario_test.cpp
    unit/collision/ccd_test.cpp
    unit/collision/ccd3d_test.cpp
    unit/dynamics/snapshot_test.cpp
    unit/dynamics/debug_draw_test.cpp
    unit/dynamics/world3_test.cpp
    fuzz/random_scene_fuzz_test.cpp
    ${VECTORS_TOOL_TEST_SOURCES}
)
target_link_libraries(vectors_tests PRIVATE Vectors::vectors Catch2::Catch2WithMain)
if(VECTORS_BUILD_TOOLS)
    target_link_libraries(vectors_tests PRIVATE Vectors::tools)
endif()
target_include_directories(
    vectors_tests
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/support"
        "${PROJECT_SOURCE_DIR}/examples/common"
)

vectors_apply_compile_settings(vectors_tests)
vectors_apply_sanitizers(vectors_tests)

if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    # Catch2's TEST_CASE macro expands __COUNTER__ at the test use site, which
    # Clang 22+ diagnoses as a C2y extension; keep -Werror for project code.
    target_compile_options(vectors_tests PRIVATE -Wno-c2y-extensions)
endif()

include(Catch)
catch_discover_tests(vectors_tests TEST_PREFIX "unit." PROPERTIES LABELS "unit")
