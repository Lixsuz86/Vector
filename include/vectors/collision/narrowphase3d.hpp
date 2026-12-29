#pragma once

#include "vectors/collision/contact_manifold3d.hpp"
#include "vectors/collision/shapes3d.hpp"
#include "vectors/math/transform3.hpp"

#include <cstdint>

namespace vectors {

/// Iteration caps for the generic GJK intersection and EPA penetration solvers.
inline constexpr int kGjkMaxIterations = 32;
inline constexpr int kEpaMaxIterations = 160;
inline constexpr Real kGjkEpaTolerance = 1.0e-5F;

/// Identifies which narrowphase path produced a 3D manifold.
enum class NarrowphasePath3 : std::uint8_t {
    None = 0,
    Analytic = 1,
    GjkEpa = 2,
};

/// Detailed 3D collision result including diagnostics for tests and debug tools.
struct CollisionResult3 {
    ContactManifold3 manifold{};
    NarrowphasePath3 path = NarrowphasePath3::None;
    std::uint8_t gjkIterations = 0U;
    std::uint8_t epaIterations = 0U;
    bool epaHitIterationCap = false;
};

/// Computes the contact manifold between two validated 3D shapes under rigid transforms.
///
/// The normal points from A to B and penetrations are non-negative for overlapping
/// shapes. Shape pairs within kContactTolerance are treated as touching. Swapping
/// A and B flips the normal while preserving depth, contact positions and iteration
/// diagnostics. Invalid shapes or non-finite transforms produce an empty manifold.
[[nodiscard]] ContactManifold3 Collide(const Shape3& shapeA, const Transform3& transformA,
                                       const Shape3& shapeB, const Transform3& transformB) noexcept;

/// Same as Collide, additionally reporting the selected path and GJK/EPA effort.
[[nodiscard]] CollisionResult3 CollideDetailed(const Shape3& shapeA, const Transform3& transformA,
                                               const Shape3& shapeB,
                                               const Transform3& transformB) noexcept;

} // namespace vectors
