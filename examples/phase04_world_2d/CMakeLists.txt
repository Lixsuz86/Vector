add_executable(vectors_phase04_check main.cpp)
target_link_libraries(vectors_phase04_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase04_check)
vectors_apply_sanitizers(vectors_phase04_check)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_definitions(vectors_phase04_check PRIVATE VECTORS_PHASE04_ENABLE_TIMING=1)
endif()

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase04.check COMMAND vectors_phase04_check)
    set_tests_properties(phase04.check PROPERTIES LABELS "phase04" TIMEOUT 60)
endif()
