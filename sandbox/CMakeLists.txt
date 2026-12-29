include(FetchContent)

# Sandbox-only render stack (ADR-004): OpenGL 3.3 Core through GLFW and GLAD.
# The physics library `vectors` never links against these dependencies.
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG 3.4
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(glfw)

FetchContent_Declare(
    glad
    GIT_REPOSITORY https://github.com/Dav1dde/glad.git
    GIT_TAG v2.0.8
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR cmake
)
FetchContent_MakeAvailable(glad)

glad_add_library(
    vectors_glad
    STATIC
    REPRODUCIBLE
    API gl:core=3.3
)

# Third-party GLAD headers use compiler extension tokens; expose the generated
# include directory as a system include so warning-as-error settings do not
# flag vendored code.
set_target_properties(vectors_glad PROPERTIES SYSTEM TRUE)

add_executable(
    vectors_sandbox
    main.cpp
    renderer.cpp
)

add_executable(
    vectors_sandbox_3d
    main3d.cpp
    renderer3d.cpp
)

foreach(sandbox_target IN ITEMS vectors_sandbox vectors_sandbox_3d)
    target_link_libraries(
        ${sandbox_target}
        PRIVATE
            Vectors::vectors
            glfw
            vectors_glad
    )
    target_compile_features(${sandbox_target} PRIVATE cxx_std_20)

    vectors_apply_compile_settings(${sandbox_target})
    vectors_apply_sanitizers(${sandbox_target})
endforeach()
