add_executable(vectors_phase02_check main.cpp)
target_link_libraries(vectors_phase02_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase02_check)
vectors_apply_sanitizers(vectors_phase02_check)

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase02.check COMMAND vectors_phase02_check)
    set_tests_properties(phase02.check PROPERTIES LABELS "phase02" TIMEOUT 60)
endif()
