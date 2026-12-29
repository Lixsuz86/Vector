#pragma once

#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/shapes3d.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"

namespace vectors::detail {

/// Target overlap depth at a 3D swept time of impact. Advancing the clamped
/// bodies slightly past first contact keeps their AABBs overlapping so the
/// next step's broadphase and narrowphase observe the pair despite float
/// rounding.
inline constexpr Real kCcd3dOverlapTarget = 0.5F * kContactTolerance;

struct SweepResult3 {
    bool hit = false;
    /// Earliest contact fraction in [0, 1] along the given displacements.
    Real fraction = 1.0F;
};

/// Finds the earliest contact between two translating 3D convex shapes whose
/// rotations stay fixed at their initial transforms.
///
/// `displacementA` and `displacementB` are full linear displacements over the
/// step in world space. A pair that already touches within kContactTolerance at
/// fraction zero reports no hit because the normal narrowphase resolves it.
/// The sweep is translational only; angular displacement is ignored.
[[nodiscard]] SweepResult3 SweepShapes3D(const Shape3& shapeA, const Transform3& transformA,
                                         const Vec3& displacementA, const Shape3& shapeB,
                                         const Transform3& transformB,
                                         const Vec3& displacementB) noexcept;

} // namespace vectors::detail
