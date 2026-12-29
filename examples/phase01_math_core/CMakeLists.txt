add_executable(vectors_phase01_check main.cpp)
target_link_libraries(vectors_phase01_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase01_check)
vectors_apply_sanitizers(vectors_phase01_check)

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase01.check COMMAND vectors_phase01_check)
    set_tests_properties(phase01.check PROPERTIES LABELS "phase01" TIMEOUT 60)
endif()
