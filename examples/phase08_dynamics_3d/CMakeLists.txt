add_executable(vectors_phase08_check main.cpp)
target_link_libraries(vectors_phase08_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase08_check)
vectors_apply_sanitizers(vectors_phase08_check)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_definitions(vectors_phase08_check PRIVATE VECTORS_PHASE08_ENABLE_TIMING=1)
endif()

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase08.check COMMAND vectors_phase08_check)
    set_tests_properties(phase08.check PROPERTIES LABELS "phase08" TIMEOUT 60)
endif()
