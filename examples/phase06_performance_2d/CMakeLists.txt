add_executable(vectors_phase06_check main.cpp)
target_link_libraries(vectors_phase06_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase06_check)
vectors_apply_sanitizers(vectors_phase06_check)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_definitions(vectors_phase06_check PRIVATE VECTORS_PHASE06_ENABLE_TIMING=1)
endif()

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase06.check COMMAND vectors_phase06_check)
    set_tests_properties(phase06.check PROPERTIES LABELS "phase06" TIMEOUT 60)
endif()
