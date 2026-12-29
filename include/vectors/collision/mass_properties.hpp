#pragma once

#include "vectors/collision/shapes.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/vec2.hpp"

namespace vectors {

/// Mass properties of a shape at unit density scaled by density.
/// Moment of inertia is the 2D polar moment about the centroid.
struct MassProperties {
    Real mass = 0.0F;
    Real inverseMass = 0.0F;
    Real momentOfInertia = 0.0F;
    Real inverseMomentOfInertia = 0.0F;
    Vec2 centroid{};
};

struct MassPropertiesResult {
    MassProperties properties{};
    ShapeError error = ShapeError::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == ShapeError::None;
    }
};

/// Computes mass, centroid and inertia from a uniform density in kg/m^2.
/// Non-positive or non-finite density is rejected with InvalidDensity.
[[nodiscard]] MassPropertiesResult ComputeMassProperties(const Shape& shape, Real density) noexcept;

} // namespace vectors
