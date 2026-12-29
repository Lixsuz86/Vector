add_executable(vectors_bench main.cpp)
target_link_libraries(vectors_bench PRIVATE Vectors::vectors)
target_include_directories(
    vectors_bench
    PRIVATE
        "${PROJECT_SOURCE_DIR}/examples/common"
)

vectors_apply_compile_settings(vectors_bench)
vectors_apply_sanitizers(vectors_bench)
