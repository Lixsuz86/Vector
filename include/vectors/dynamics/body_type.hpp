#pragma once

#include <cstdint>

namespace vectors {

enum class BodyType : std::uint8_t {
    Static,
    Dynamic,
    Kinematic,
};

/// Collision-detection mode for a moving 2D or 3D body.
///
/// Discrete integrates the transform without a sweep and can tunnel through
/// thin shapes at high speed. Continuous performs a translational swept
/// time-of-impact test against other bodies so the earliest impact of each
/// step is reached without passing through; rotation is still integrated and
/// rotational tunneling is not covered. Continuous mode has no effect on
/// static or sleeping bodies. In 3D, swept convex-shape queries cover sphere,
/// capsule, box and convex hull bodies against static, kinematic and dynamic
/// targets, including rotated obstacles.
enum class MotionQuality : std::uint8_t {
    Discrete,
    Continuous,
};

} // namespace vectors
