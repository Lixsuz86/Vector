add_library(
    vectors
    STATIC
    version.cpp
    collision/broadphase.cpp
    collision/broadphase3.cpp
    collision/ccd.cpp
    collision/ccd3d.cpp
    collision/mass_properties.cpp
    collision/mass_properties3d.cpp
    collision/narrowphase.cpp
    collision/narrowphase3d.cpp
    collision/shapes.cpp
    collision/shapes3d.cpp
    constraints/joints.cpp
    constraints/joints3d.cpp
    dynamics/body.cpp
    dynamics/body3.cpp
    dynamics/material.cpp
    world/world.cpp
    world/world3.cpp
)
add_library(Vectors::vectors ALIAS vectors)

target_compile_features(vectors PUBLIC cxx_std_20)
target_include_directories(
    vectors
    PUBLIC
        "${PROJECT_SOURCE_DIR}/include"
    PRIVATE
        "${PROJECT_SOURCE_DIR}/src"
)

vectors_apply_compile_settings(vectors)
vectors_apply_sanitizers(vectors)
