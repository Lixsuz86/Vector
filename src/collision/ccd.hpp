#pragma once

#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"

namespace vectors::detail {

/// Target overlap depth at a swept time of impact. Advancing the clamped bodies
/// slightly past first contact keeps their AABBs overlapping so the normal
/// broadphase/narrowphase step observes the pair despite floating-point rounding.
inline constexpr Real kCcdOverlapTarget = 0.5F * kContactTolerance;

struct SweepResult {
    bool hit = false;
    /// Earliest contact fraction in [0, 1] along the given displacements.
    Real fraction = 1.0F;
};

/// Finds the earliest contact between two translating shapes whose rotations
/// stay fixed at their initial transforms.
///
/// `displacementA` and `displacementB` are the full linear displacements of each
/// body over the step in world space; the query advances both shapes by the same
/// fraction. A pair that already touches (within kContactTolerance) at fraction
/// zero reports no hit because the normal narrowphase resolves it. The query is
/// translational: angular displacement is ignored.
[[nodiscard]] SweepResult SweepShapes(const Shape& shapeA, const Transform2& transformA,
                                      const Vec2& displacementA, const Shape& shapeB,
                                      const Transform2& transformB,
                                      const Vec2& displacementB) noexcept;

} // namespace vectors::detail
