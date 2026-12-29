add_library(vectors_tools STATIC snapshot_io.cpp)
add_library(Vectors::tools ALIAS vectors_tools)

target_compile_features(vectors_tools PUBLIC cxx_std_20)
target_include_directories(
    vectors_tools
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
)
target_link_libraries(vectors_tools PUBLIC Vectors::vectors)

vectors_apply_compile_settings(vectors_tools)
vectors_apply_sanitizers(vectors_tools)
