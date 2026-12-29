add_library(vectors_example_common STATIC check_harness.cpp)
add_library(Vectors::example_common ALIAS vectors_example_common)

target_compile_features(vectors_example_common PUBLIC cxx_std_20)
target_include_directories(
    vectors_example_common
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

vectors_apply_compile_settings(vectors_example_common)
vectors_apply_sanitizers(vectors_example_common)
