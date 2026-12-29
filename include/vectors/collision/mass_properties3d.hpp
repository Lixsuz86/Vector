#pragma once

#include "vectors/collision/shapes3d.hpp"
#include "vectors/math/mat3.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/vec3.hpp"

namespace vectors {

/// Mass properties of a 3D shape at unit density scaled by density.
///
/// The inertia tensor is expressed in the shape's local frame about the center
/// of mass. For spheres, boxes and capsules the center of mass is the origin;
/// a convex hull may have a shifted centroid.
struct MassProperties3 {
    Real mass = 0.0F;
    Real inverseMass = 0.0F;
    Vec3 centerOfMass{};
    Mat3 inertia{};
    Mat3 inverseInertia{};
};

struct MassProperties3Result {
    MassProperties3 properties{};
    Shape3Error error = Shape3Error::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == Shape3Error::None;
    }
};

/// Computes mass, center of mass and 3x3 inertia tensor about the center of mass.
/// Non-positive or non-finite density is rejected with InvalidDensity.
[[nodiscard]] MassProperties3Result ComputeMassProperties(const Shape3& shape,
                                                          Real density) noexcept;

} // namespace vectors
