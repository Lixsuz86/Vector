add_executable(vectors_phase07_check main.cpp)
target_link_libraries(vectors_phase07_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase07_check)
vectors_apply_sanitizers(vectors_phase07_check)

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase07.check COMMAND vectors_phase07_check)
    set_tests_properties(phase07.check PROPERTIES LABELS "phase07" TIMEOUT 60)
endif()
