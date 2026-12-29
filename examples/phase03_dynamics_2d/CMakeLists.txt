add_executable(vectors_phase03_check main.cpp)
target_link_libraries(vectors_phase03_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase03_check)
vectors_apply_sanitizers(vectors_phase03_check)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_definitions(vectors_phase03_check PRIVATE VECTORS_PHASE03_ENABLE_TIMING=1)
endif()

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase03.check COMMAND vectors_phase03_check)
    set_tests_properties(phase03.check PROPERTIES LABELS "phase03" TIMEOUT 60)
endif()
