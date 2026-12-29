#pragma once

#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/transform2.hpp"

namespace vectors::detail {

/// World-space AABB for a shape already validated by a World body. Skips the
/// shape validation pass that the public ComputeWorldAabb performs.
[[nodiscard]] AABB2 ComputeWorldAabbTrusted(const Shape& shape,
                                            const Transform2& transform) noexcept;

/// Contact manifold for shapes already validated by World bodies. Still
/// rejects non-finite transforms so solver state always stays finite.
[[nodiscard]] ContactManifold CollideTrusted(const Shape& shapeA, const Transform2& transformA,
                                             const Shape& shapeB,
                                             const Transform2& transformB) noexcept;

} // namespace vectors::detail
