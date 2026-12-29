add_executable(vectors_phase00_check main.cpp)
target_link_libraries(vectors_phase00_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase00_check)
vectors_apply_sanitizers(vectors_phase00_check)

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase00.check COMMAND vectors_phase00_check)
    set_tests_properties(phase00.check PROPERTIES LABELS "phase00" TIMEOUT 60)
endif()
