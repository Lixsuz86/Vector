#pragma once

#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/math/transform2.hpp"

namespace vectors {

/// Computes the contact manifold between two shapes under rigid transforms.
///
/// The normal points from A to B and pen depths are positive for overlapping
/// shapes. Pairs within kContactTolerance of each other are treated as touching
/// for every shape combination (penetration is clamped at zero for a gap).
/// Shape pairs are canonicalized internally, so swapping A and B exactly negates
/// the normal while preserving depth, points, and feature ids. Invalid shapes or
/// non-finite transforms produce an empty manifold.
[[nodiscard]] ContactManifold Collide(const Shape& shapeA, const Transform2& transformA,
                                      const Shape& shapeB, const Transform2& transformB) noexcept;

} // namespace vectors
