add_executable(vectors_phase09_check main.cpp)
target_link_libraries(vectors_phase09_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase09_check)
vectors_apply_sanitizers(vectors_phase09_check)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_definitions(vectors_phase09_check PRIVATE VECTORS_PHASE09_ENABLE_TIMING=1)
endif()

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase09.check COMMAND vectors_phase09_check)
    set_tests_properties(phase09.check PROPERTIES LABELS "phase09" TIMEOUT 60)
endif()
