add_executable(vectors_phase05_check main.cpp)
target_link_libraries(vectors_phase05_check PRIVATE Vectors::vectors Vectors::example_common)

vectors_apply_compile_settings(vectors_phase05_check)
vectors_apply_sanitizers(vectors_phase05_check)

if(VECTORS_BUILD_TESTS)
    add_test(NAME phase05.check COMMAND vectors_phase05_check)
    set_tests_properties(phase05.check PROPERTIES LABELS "phase05" TIMEOUT 60)
endif()
