#include "vectors/collision/narrowphase3d.hpp"

#include "collision/hull3_internal.hpp"
#include "vectors/collision/contact_manifold.hpp"
#include "vectors/math/basis3.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace vectors {

namespace {

constexpr Real kSegmentEpsilon = 1.0e-8F;
constexpr Real kSimplexBaryTolerance = 1.0e-6F;
constexpr Real kSimplexInsideTolerance = 1.0e-5F;
constexpr Real kSimplexVolumeTolerance = 1.0e-12F;
constexpr Real kGjkProgressTolerance = 1.0e-7F;
constexpr Real kGjkDuplicateToleranceSquared = 1.0e-12F; // (1e-6 m)^2
constexpr Real kBoxBoxAxisTieTolerance = 1.0e-4F;
// Float EPA faces become ill-conditioned slivers once the depth improvement
// falls below this; stopping earlier keeps the horizon mesh convex and still
// bounds the depth error well inside the 2e-3 analytic test tolerance.
constexpr Real kEpaDistanceTolerance = 5.0e-5F;
constexpr Real kEpaFaceTolerance = 1.0e-6F;
constexpr Real kEpaDuplicateToleranceSquared = 1.0e-12F; // (1e-6 m)^2
constexpr Real kEpaInsideTolerance = 1.0e-4F;
constexpr Real kSegmentPlateauTolerance = 1.0e-7F;
constexpr std::size_t kEpaMaxVertices = 192U;
constexpr std::size_t kEpaMaxFaces = 384U;

[[nodiscard]] bool IsFiniteVec3(const Vec3& value) noexcept {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

[[nodiscard]] bool IsFiniteQuat(const Quat& value) noexcept {
    return std::isfinite(value.w) && std::isfinite(value.x) && std::isfinite(value.y) &&
           std::isfinite(value.z);
}

[[nodiscard]] bool IsFiniteTransform(const Transform3& transform) noexcept {
    if (!IsFiniteVec3(transform.Translation()) || !IsFiniteQuat(transform.Rotation())) {
        return false;
    }
    return transform.Rotation().LengthSquared() > 0.0F;
}

[[nodiscard]] int CompareReal(Real lhs, Real rhs) noexcept {
    if (lhs < rhs) {
        return -1;
    }
    if (rhs < lhs) {
        return 1;
    }
    return 0;
}

[[nodiscard]] int CompareVec3(const Vec3& lhs, const Vec3& rhs) noexcept {
    int comparison = CompareReal(lhs.x, rhs.x);
    if (comparison != 0) {
        return comparison;
    }
    comparison = CompareReal(lhs.y, rhs.y);
    if (comparison != 0) {
        return comparison;
    }
    return CompareReal(lhs.z, rhs.z);
}

[[nodiscard]] int CompareShapeData(const Shape3& lhs, const Shape3& rhs) noexcept {
    const int typeComparison =
        CompareReal(static_cast<Real>(lhs.type), static_cast<Real>(rhs.type));
    if (typeComparison != 0) {
        return typeComparison;
    }
    switch (lhs.type) {
    case Shape3Type::Sphere:
        return CompareReal(lhs.sphere.radius, rhs.sphere.radius);
    case Shape3Type::Capsule: {
        int comparison = CompareReal(lhs.capsule.radius, rhs.capsule.radius);
        if (comparison != 0) {
            return comparison;
        }
        return CompareReal(lhs.capsule.halfHeight, rhs.capsule.halfHeight);
    }
    case Shape3Type::Box:
        return CompareVec3(lhs.box.halfExtents, rhs.box.halfExtents);
    case Shape3Type::ConvexHull: {
        if (lhs.hull.vertexCount != rhs.hull.vertexCount) {
            return lhs.hull.vertexCount < rhs.hull.vertexCount ? -1 : 1;
        }
        for (std::size_t i = 0U; i < lhs.hull.vertexCount; ++i) {
            const int comparison = CompareVec3(lhs.hull.vertices[i], rhs.hull.vertices[i]);
            if (comparison != 0) {
                return comparison;
            }
        }
        return 0;
    }
    }
    return 0;
}

/// Total order over shape data and pose so A/B results can be computed once in
/// canonical order and mirrored exactly when the caller swaps arguments.
[[nodiscard]] int CompareShapeKeys(const Shape3& shapeA, const Transform3& transformA,
                                   const Shape3& shapeB, const Transform3& transformB) noexcept {
    int comparison = CompareShapeData(shapeA, shapeB);
    if (comparison != 0) {
        return comparison;
    }
    comparison = CompareVec3(transformA.Translation(), transformB.Translation());
    if (comparison != 0) {
        return comparison;
    }
    const Quat& qa = transformA.Rotation();
    const Quat& qb = transformB.Rotation();
    comparison = CompareReal(qa.w, qb.w);
    if (comparison != 0) {
        return comparison;
    }
    comparison = CompareReal(qa.x, qb.x);
    if (comparison != 0) {
        return comparison;
    }
    comparison = CompareReal(qa.y, qb.y);
    if (comparison != 0) {
        return comparison;
    }
    return CompareReal(qa.z, qb.z);
}

[[nodiscard]] ContactPoint3 MakeContactPoint(const Vec3& position, Real penetration,
                                             std::uint32_t featureId) noexcept {
    ContactPoint3 point{};
    point.position = position;
    point.penetration = penetration > 0.0F ? penetration : 0.0F;
    point.featureId = featureId;
    return point;
}

[[nodiscard]] ContactManifold3 MakeSinglePointManifold(Vec3 normal, const Vec3& position,
                                                       Real penetration,
                                                       std::uint32_t featureId) noexcept {
    if (!IsFiniteVec3(normal)) {
        normal = Vec3{1.0F, 0.0F, 0.0F};
    }
    const Real length = normal.Length();
    if (length <= 0.0F) {
        normal = Vec3{1.0F, 0.0F, 0.0F};
    } else {
        normal /= length;
    }
    ContactManifold3 manifold{};
    manifold.normal = normal;
    manifold.pointCount = 1U;
    manifold.points[0] = MakeContactPoint(position, penetration, featureId);
    if (!IsFiniteVec3(manifold.points[0].position)) {
        manifold.points[0].position = Vec3{};
    }
    return manifold;
}

[[nodiscard]] CollisionResult3 AnalyticResult(ContactManifold3 manifold) noexcept {
    CollisionResult3 result{};
    result.manifold = manifold;
    if (manifold.IsTouching()) {
        result.path = NarrowphasePath3::Analytic;
    }
    return result;
}

[[nodiscard]] Real ClosestSegmentSegment(const Vec3& p1, const Vec3& q1, const Vec3& p2,
                                         const Vec3& q2, Vec3& outC1, Vec3& outC2) noexcept {
    const Vec3 d1 = q1 - p1;
    const Vec3 d2 = q2 - p2;
    const Vec3 r = p1 - p2;
    const Real a = Dot(d1, d1);
    const Real e = Dot(d2, d2);
    const Real f = Dot(d2, r);
    Real s = 0.0F;
    Real t = 0.0F;
    if (a <= kSegmentEpsilon && e <= kSegmentEpsilon) {
        outC1 = p1;
        outC2 = p2;
        return (outC2 - outC1).Length();
    }
    if (a <= kSegmentEpsilon) {
        s = 0.0F;
        t = std::clamp(f / e, 0.0F, 1.0F);
    } else {
        const Real c = Dot(d1, r);
        if (e <= kSegmentEpsilon) {
            t = 0.0F;
            s = std::clamp(-c / a, 0.0F, 1.0F);
        } else {
            const Real b = Dot(d1, d2);
            const Real denominator = a * e - b * b;
            if (denominator > kSegmentEpsilon) {
                s = std::clamp((b * f - c * e) / denominator, 0.0F, 1.0F);
            } else {
                s = 0.0F;
            }
            t = (b * s + f) / e;
            if (t < 0.0F) {
                t = 0.0F;
                s = std::clamp(-c / a, 0.0F, 1.0F);
            } else if (t > 1.0F) {
                t = 1.0F;
                s = std::clamp((b - c) / a, 0.0F, 1.0F);
            }
        }
    }
    outC1 = p1 + d1 * s;
    outC2 = p2 + d2 * t;
    return (outC2 - outC1).Length();
}

[[nodiscard]] Real ClosestPointTriangle(const Vec3& a, const Vec3& b, const Vec3& c,
                                        Vec3& outClosest, Real& outU, Real& outV,
                                        Real& outW) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = -a;
    const Real d1 = Dot(ab, ap);
    const Real d2 = Dot(ac, ap);
    if (d1 <= 0.0F && d2 <= 0.0F) {
        outClosest = a;
        outU = 1.0F;
        outV = 0.0F;
        outW = 0.0F;
        return (outClosest).LengthSquared();
    }

    const Vec3 bp = -b;
    const Real d3 = Dot(ab, bp);
    const Real d4 = Dot(ac, bp);
    if (d3 >= 0.0F && d4 <= d3) {
        outClosest = b;
        outU = 0.0F;
        outV = 1.0F;
        outW = 0.0F;
        return outClosest.LengthSquared();
    }

    const Real vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0F && d1 >= 0.0F && d3 <= 0.0F) {
        const Real denominator = d1 - d3;
        const Real v = denominator > 0.0F ? d1 / denominator : 0.0F;
        outClosest = a + ab * v;
        outU = 1.0F - v;
        outV = v;
        outW = 0.0F;
        return outClosest.LengthSquared();
    }

    const Vec3 cp = -c;
    const Real d5 = Dot(ab, cp);
    const Real d6 = Dot(ac, cp);
    if (d6 >= 0.0F && d5 <= d6) {
        outClosest = c;
        outU = 0.0F;
        outV = 0.0F;
        outW = 1.0F;
        return outClosest.LengthSquared();
    }

    const Real vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0F && d2 >= 0.0F && d6 <= 0.0F) {
        const Real denominator = d2 - d6;
        const Real w = denominator > 0.0F ? d2 / denominator : 0.0F;
        outClosest = a + ac * w;
        outU = 1.0F - w;
        outV = 0.0F;
        outW = w;
        return outClosest.LengthSquared();
    }

    const Real va = d3 * d6 - d5 * d4;
    if (va <= 0.0F && (d4 - d3) >= 0.0F && (d5 - d6) >= 0.0F) {
        const Real denominator = (d4 - d3) + (d5 - d6);
        const Real w = denominator > 0.0F ? (d4 - d3) / denominator : 0.0F;
        outClosest = b + (c - b) * w;
        outU = 0.0F;
        outV = 1.0F - w;
        outW = w;
        return outClosest.LengthSquared();
    }

    const Real sum = va + vb + vc;
    if (sum <= 0.0F) {
        outClosest = a;
        outU = 1.0F;
        outV = 0.0F;
        outW = 0.0F;
        return outClosest.LengthSquared();
    }
    const Real inverseSum = 1.0F / sum;
    const Real v = vb * inverseSum;
    const Real w = vc * inverseSum;
    outClosest = a + ab * v + ac * w;
    outU = 1.0F - v - w;
    outV = v;
    outW = w;
    return outClosest.LengthSquared();
}

// ---------------------------------------------------------------------------
// Analytic fast paths
// ---------------------------------------------------------------------------

[[nodiscard]] ContactManifold3 CollideSphereSphere(const Shape3& shapeA,
                                                   const Transform3& transformA,
                                                   const Shape3& shapeB,
                                                   const Transform3& transformB) noexcept {
    const Vec3 centerA = transformA.Translation();
    const Vec3 centerB = transformB.Translation();
    const Real radiusA = shapeA.sphere.radius;
    const Real radiusB = shapeB.sphere.radius;
    const Vec3 delta = centerB - centerA;
    const Real distance = delta.Length();
    if (distance > radiusA + radiusB + kContactTolerance) {
        return ContactManifold3{};
    }
    const Vec3 normal = distance > kSegmentEpsilon ? delta / distance : Vec3{1.0F, 0.0F, 0.0F};
    const Real penetration = std::max(0.0F, radiusA + radiusB - distance);
    const Vec3 surfaceA = centerA + normal * radiusA;
    const Vec3 surfaceB = centerB - normal * radiusB;
    return MakeSinglePointManifold(normal, (surfaceA + surfaceB) * 0.5F, penetration,
                                   PackFeature3(FeatureKind3::Vertex, 0U));
}

[[nodiscard]] ContactManifold3 CollideSphereBox(const Shape3& sphereShape,
                                                const Transform3& sphereTransform,
                                                const Shape3& boxShape,
                                                const Transform3& boxTransform) noexcept {
    const Real radius = sphereShape.sphere.radius;
    const Vec3& halfExtents = boxShape.box.halfExtents;
    const Vec3 centerLocal = boxTransform.InverseTransformPoint(sphereTransform.Translation());

    const Vec3 closestLocal{std::clamp(centerLocal.x, -halfExtents.x, halfExtents.x),
                            std::clamp(centerLocal.y, -halfExtents.y, halfExtents.y),
                            std::clamp(centerLocal.z, -halfExtents.z, halfExtents.z)};
    const Vec3 difference = centerLocal - closestLocal;
    const Real distance = difference.Length();

    Vec3 localNormal{};
    Vec3 pointLocal{};
    Real penetration = 0.0F;
    std::uint32_t featureIndex = 0U;

    if (distance > kSegmentEpsilon) {
        if (distance > radius + kContactTolerance) {
            return ContactManifold3{};
        }
        localNormal = -difference / distance;
        penetration = std::max(0.0F, radius - distance);
        const Vec3 sphereSurface = centerLocal + localNormal * radius;
        pointLocal = (sphereSurface + closestLocal) * 0.5F;
        featureIndex = 0U;
    } else {
        // Sphere center is inside or on the box: choose the nearest face.
        const Real marginX = halfExtents.x - std::fabs(centerLocal.x);
        const Real marginY = halfExtents.y - std::fabs(centerLocal.y);
        const Real marginZ = halfExtents.z - std::fabs(centerLocal.z);
        Vec3 outward{1.0F, 0.0F, 0.0F};
        Real margin = marginX;
        std::uint32_t axis = 0U;
        if (marginY < margin) {
            margin = marginY;
            outward = Vec3{0.0F, 1.0F, 0.0F};
            axis = 1U;
        }
        if (marginZ < margin) {
            margin = marginZ;
            outward = Vec3{0.0F, 0.0F, 1.0F};
            axis = 2U;
        }
        Real sign = 1.0F;
        if ((axis == 0U && centerLocal.x < 0.0F) || (axis == 1U && centerLocal.y < 0.0F) ||
            (axis == 2U && centerLocal.z < 0.0F)) {
            sign = -1.0F;
        }
        localNormal = outward * (-sign);
        const Vec3 faceOutward = outward * sign;
        const Vec3 facePoint = centerLocal + faceOutward * margin;
        const Vec3 sphereSurface = centerLocal + faceOutward * radius;
        pointLocal = (sphereSurface + facePoint) * 0.5F;
        penetration = radius + margin;
        featureIndex = axis * 2U + (sign < 0.0F ? 1U : 0U);
    }

    const Vec3 worldNormal = boxTransform.TransformVector(localNormal).NormalizedOrZero();
    const Vec3 worldPoint = boxTransform.TransformPoint(pointLocal);
    return MakeSinglePointManifold(worldNormal, worldPoint, penetration,
                                   PackFeature3(FeatureKind3::Face, featureIndex));
}

[[nodiscard]] ContactManifold3 CollideSphereCapsule(const Shape3& sphereShape,
                                                    const Transform3& sphereTransform,
                                                    const Shape3& capsuleShape,
                                                    const Transform3& capsuleTransform) noexcept {
    const Real sphereRadius = sphereShape.sphere.radius;
    const Real capsuleRadius = capsuleShape.capsule.radius;
    const Real halfHeight = capsuleShape.capsule.halfHeight;
    const Vec3 axis = capsuleTransform.TransformVector(Vec3{0.0F, halfHeight, 0.0F});
    const Vec3 capsuleCenter = capsuleTransform.Translation();
    const Vec3 segmentA = capsuleCenter - axis;
    const Vec3 segmentB = capsuleCenter + axis;
    const Vec3 sphereCenter = sphereTransform.Translation();
    const Vec3 segment = segmentB - segmentA;
    const Real segmentLengthSquared = segment.LengthSquared();
    Real t = 0.0F;
    if (segmentLengthSquared > kSegmentEpsilon) {
        t = std::clamp(Dot(sphereCenter - segmentA, segment) / segmentLengthSquared, 0.0F, 1.0F);
    }
    const Vec3 closest = segmentA + segment * t;
    const Vec3 delta = sphereCenter - closest;
    const Real distance = delta.Length();
    if (distance > sphereRadius + capsuleRadius + kContactTolerance) {
        return ContactManifold3{};
    }

    Vec3 normal{};
    if (distance > kSegmentEpsilon) {
        normal = (closest - sphereCenter) / distance;
    } else {
        const Vec3 axisDirection =
            halfHeight > 0.0F ? axis.NormalizedOrZero() : Vec3{0.0F, 1.0F, 0.0F};
        normal = BuildOrthonormalBasis(axisDirection).tangent;
    }
    const Real penetration = std::max(0.0F, sphereRadius + capsuleRadius - distance);
    const Vec3 sphereSurface = sphereCenter + normal * sphereRadius;
    const Vec3 capsuleSurface = closest - normal * capsuleRadius;
    return MakeSinglePointManifold(normal, (sphereSurface + capsuleSurface) * 0.5F, penetration,
                                   PackFeature3(FeatureKind3::Edge, 0U));
}

[[nodiscard]] ContactManifold3 CollideCapsuleCapsule(const Shape3& shapeA,
                                                     const Transform3& transformA,
                                                     const Shape3& shapeB,
                                                     const Transform3& transformB) noexcept {
    const Real radiusA = shapeA.capsule.radius;
    const Real radiusB = shapeB.capsule.radius;
    const Vec3 axisA = transformA.TransformVector(Vec3{0.0F, shapeA.capsule.halfHeight, 0.0F});
    const Vec3 axisB = transformB.TransformVector(Vec3{0.0F, shapeB.capsule.halfHeight, 0.0F});
    const Vec3 pA0 = transformA.Translation() - axisA;
    const Vec3 pA1 = transformA.Translation() + axisA;
    const Vec3 pB0 = transformB.Translation() - axisB;
    const Vec3 pB1 = transformB.Translation() + axisB;
    Vec3 closestA{};
    Vec3 closestB{};
    const Real distance = ClosestSegmentSegment(pA0, pA1, pB0, pB1, closestA, closestB);
    if (distance > radiusA + radiusB + kContactTolerance) {
        return ContactManifold3{};
    }

    Vec3 normal{};
    if (distance > kSegmentEpsilon) {
        normal = (closestB - closestA) / distance;
    } else {
        const Vec3 directionA =
            shapeA.capsule.halfHeight > 0.0F ? axisA.NormalizedOrZero() : Vec3{0.0F, 1.0F, 0.0F};
        const Vec3 directionB =
            shapeB.capsule.halfHeight > 0.0F ? axisB.NormalizedOrZero() : Vec3{0.0F, 1.0F, 0.0F};
        const Vec3 crossed = Cross(directionA, directionB);
        normal = crossed.LengthSquared() > kSegmentEpsilon
                     ? crossed.NormalizedOrZero()
                     : BuildOrthonormalBasis(directionA).tangent;
    }
    const Real penetration = std::max(0.0F, radiusA + radiusB - distance);
    const Vec3 surfaceA = closestA + normal * radiusA;
    const Vec3 surfaceB = closestB - normal * radiusB;
    return MakeSinglePointManifold(normal, (surfaceA + surfaceB) * 0.5F, penetration,
                                   PackFeature3(FeatureKind3::Edge, 0U));
}

[[nodiscard]] Real PointAabbDistanceSquared(const Vec3& point, const Vec3& halfExtents) noexcept {
    const Vec3 clamped{std::clamp(point.x, -halfExtents.x, halfExtents.x),
                       std::clamp(point.y, -halfExtents.y, halfExtents.y),
                       std::clamp(point.z, -halfExtents.z, halfExtents.z)};
    return (point - clamped).LengthSquared();
}

/// Finds the closest point on a segment to an origin-centered AABB by testing
/// every interval where the active clamp axes stay constant.
[[nodiscard]] Real ClosestSegmentAabb(const Vec3& localA, const Vec3& localB,
                                      const Vec3& halfExtents, Vec3& outPoint) noexcept {
    const Vec3 direction = localB - localA;
    std::array<Real, 8> breakpoints{};
    std::size_t breakpointCount = 0U;
    breakpoints[breakpointCount++] = 0.0F;
    breakpoints[breakpointCount++] = 1.0F;
    const Real components[3] = {direction.x, direction.y, direction.z};
    const Real starts[3] = {localA.x, localA.y, localA.z};
    const Real extents[3] = {halfExtents.x, halfExtents.y, halfExtents.z};
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
        if (std::fabs(components[axis]) <= kSegmentEpsilon) {
            continue;
        }
        const Real low = (-extents[axis] - starts[axis]) / components[axis];
        const Real high = (extents[axis] - starts[axis]) / components[axis];
        if (low > 0.0F && low < 1.0F) {
            breakpoints[breakpointCount++] = low;
        }
        if (high > 0.0F && high < 1.0F) {
            breakpoints[breakpointCount++] = high;
        }
    }
    // Insertion sort over at most eight breakpoints keeps the fixed bound
    // visible to the optimizer and avoids generic sort array-bound warnings.
    for (std::size_t i = 1U; i < breakpointCount; ++i) {
        const Real value = breakpoints[i];
        std::size_t j = i;
        while (j > 0U && breakpoints[j - 1U] > value) {
            breakpoints[j] = breakpoints[j - 1U];
            --j;
        }
        breakpoints[j] = value;
    }
    std::size_t uniqueCount = 0U;
    for (std::size_t i = 0U; i < breakpointCount; ++i) {
        if (uniqueCount == 0U ||
            std::fabs(breakpoints[i] - breakpoints[uniqueCount - 1U]) > 1.0e-6F) {
            breakpoints[uniqueCount++] = breakpoints[i];
        }
    }

    Real bestDistanceSquared = std::numeric_limits<Real>::max();
    Real minimumT = 0.0F;
    Real maximumT = 0.0F;
    const auto evaluate = [&](Real t) noexcept {
        const Vec3 point = localA + direction * t;
        const Real distanceSquared = PointAabbDistanceSquared(point, halfExtents);
        if (distanceSquared < bestDistanceSquared - kSegmentPlateauTolerance) {
            bestDistanceSquared = distanceSquared;
            minimumT = t;
            maximumT = t;
        } else if (distanceSquared <= bestDistanceSquared + kSegmentPlateauTolerance) {
            if (distanceSquared < bestDistanceSquared) {
                bestDistanceSquared = distanceSquared;
            }
            minimumT = std::min(minimumT, t);
            maximumT = std::max(maximumT, t);
        }
    };
    evaluate(0.0F);
    evaluate(1.0F);
    for (std::size_t interval = 0U; interval + 1U < uniqueCount; ++interval) {
        const Real left = breakpoints[interval];
        const Real right = breakpoints[interval + 1U];
        if (right - left <= 1.0e-7F) {
            continue;
        }
        const Real middle = 0.5F * (left + right);
        const Vec3 middlePoint = localA + direction * middle;
        const Real middleComponents[3] = {middlePoint.x, middlePoint.y, middlePoint.z};
        Real numerator = 0.0F;
        Real denominator = 0.0F;
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            if (middleComponents[axis] > extents[axis]) {
                const Real offset = starts[axis] - extents[axis];
                numerator += components[axis] * offset;
                denominator += components[axis] * components[axis];
            } else if (middleComponents[axis] < -extents[axis]) {
                const Real offset = starts[axis] + extents[axis];
                numerator += components[axis] * offset;
                denominator += components[axis] * components[axis];
            }
        }
        Real candidate = left;
        if (denominator > kSegmentEpsilon) {
            candidate = std::clamp(-numerator / denominator, left, right);
        }
        evaluate(candidate);
        evaluate(left);
        evaluate(right);
    }
    // Choose the midpoint of the flat minimum interval so a capsule parallel
    // to a box face touches near the center of the shared span.
    outPoint = localA + direction * (0.5F * (minimumT + maximumT));
    return bestDistanceSquared;
}

// ---------------------------------------------------------------------------
// GJK + EPA
// ---------------------------------------------------------------------------

struct SupportPoint3 {
    Vec3 v{};
    Vec3 a{};
    Vec3 b{};
};

struct Simplex3 {
    std::array<SupportPoint3, 4> points{};
    int count = 0;
};

[[nodiscard]] SupportPoint3 CsoSupport(const Shape3& shapeA, const Transform3& transformA,
                                       const Shape3& shapeB, const Transform3& transformB,
                                       const Vec3& direction) noexcept {
    const Vec3 pointA = SupportPoint(shapeA, transformA, direction);
    const Vec3 pointB = SupportPoint(shapeB, transformB, -direction);
    return SupportPoint3{pointA - pointB, pointA, pointB};
}

[[nodiscard]] bool ReduceTriangle(Simplex3& simplex, Vec3& closest) noexcept {
    const SupportPoint3& a = simplex.points[0];
    const SupportPoint3& b = simplex.points[1];
    const SupportPoint3& c = simplex.points[2];
    Real u = 0.0F;
    Real v = 0.0F;
    Real w = 0.0F;
    closest = Vec3{};
    const Real distanceSquared = ClosestPointTriangle(a.v, b.v, c.v, closest, u, v, w);
    const SupportPoint3 copy0 = a;
    const SupportPoint3 copy1 = b;
    const SupportPoint3 copy2 = c;

    if (u > kSimplexBaryTolerance && v > kSimplexBaryTolerance && w > kSimplexBaryTolerance) {
        simplex.points[0] = copy0;
        simplex.points[1] = copy1;
        simplex.points[2] = copy2;
        simplex.count = 3;
    } else if (v > kSimplexBaryTolerance && w > kSimplexBaryTolerance) {
        simplex.points[0] = copy1;
        simplex.points[1] = copy2;
        simplex.count = 2;
    } else if (u > kSimplexBaryTolerance && w > kSimplexBaryTolerance) {
        simplex.points[0] = copy0;
        simplex.points[1] = copy2;
        simplex.count = 2;
    } else if (u > kSimplexBaryTolerance && v > kSimplexBaryTolerance) {
        simplex.points[0] = copy0;
        simplex.points[1] = copy1;
        simplex.count = 2;
    } else if (u >= v && u >= w) {
        simplex.points[0] = copy0;
        simplex.count = 1;
    } else if (v >= w) {
        simplex.points[0] = copy1;
        simplex.count = 1;
    } else {
        simplex.points[0] = copy2;
        simplex.count = 1;
    }
    if (simplex.count == 2) {
        // Refine a segment subset to its endpoints or closest point.
        const Vec3 segment = simplex.points[1].v - simplex.points[0].v;
        const Real lengthSquared = segment.LengthSquared();
        if (lengthSquared > kSegmentEpsilon) {
            const Real t =
                std::clamp(Dot(-simplex.points[0].v, segment) / lengthSquared, 0.0F, 1.0F);
            const Vec3 refined = simplex.points[0].v + segment * t;
            closest = refined;
            if (t <= kSimplexBaryTolerance) {
                simplex.count = 1;
            } else if (t >= 1.0F - kSimplexBaryTolerance) {
                simplex.points[0] = simplex.points[1];
                simplex.count = 1;
            }
        }
    }
    return distanceSquared <= kGjkEpaTolerance * kGjkEpaTolerance;
}

[[nodiscard]] bool ReduceSegment(Simplex3& simplex, Vec3& closest) noexcept {
    const Vec3 a = simplex.points[0].v;
    const Vec3 b = simplex.points[1].v;
    const Vec3 segment = b - a;
    const Real lengthSquared = segment.LengthSquared();
    if (lengthSquared <= kSegmentEpsilon) {
        simplex.count = 1;
        simplex.points[0] = SupportPoint3{a, simplex.points[0].a, simplex.points[0].b};
        closest = a;
        return closest.LengthSquared() <= kGjkEpaTolerance * kGjkEpaTolerance;
    }
    const Real t = std::clamp(Dot(-a, segment) / lengthSquared, 0.0F, 1.0F);
    closest = a + segment * t;
    if (t <= kSimplexBaryTolerance) {
        simplex.count = 1;
    } else if (t >= 1.0F - kSimplexBaryTolerance) {
        simplex.points[0] = simplex.points[1];
        simplex.count = 1;
    }
    return closest.LengthSquared() <= kGjkEpaTolerance * kGjkEpaTolerance;
}

[[nodiscard]] bool ReduceTetrahedron(Simplex3& simplex, Vec3& closest) noexcept {
    const SupportPoint3 p0 = simplex.points[0];
    const SupportPoint3 p1 = simplex.points[1];
    const SupportPoint3 p2 = simplex.points[2];
    const SupportPoint3 p3 = simplex.points[3];

    const Vec3 e1 = p1.v - p0.v;
    const Vec3 e2 = p2.v - p0.v;
    const Vec3 e3 = p3.v - p0.v;
    const Real determinant = Dot(e1, Cross(e2, e3));
    if (std::fabs(determinant) > kSimplexVolumeTolerance) {
        const Real w0 = Dot(p1.v, Cross(p2.v, p3.v)) / determinant;
        const Real w1 = Dot(p0.v, Cross(p3.v, p2.v)) / determinant;
        const Real w2 = Dot(p0.v, Cross(p1.v, p3.v)) / determinant;
        const Real w3 = Dot(p0.v, Cross(p2.v, p1.v)) / determinant;
        if (w0 >= -kSimplexInsideTolerance && w1 >= -kSimplexInsideTolerance &&
            w2 >= -kSimplexInsideTolerance && w3 >= -kSimplexInsideTolerance) {
            simplex.points[0] = p0;
            simplex.points[1] = p1;
            simplex.points[2] = p2;
            simplex.points[3] = p3;
            simplex.count = 4;
            closest = Vec3{};
            return true;
        }
    }

    const SupportPoint3 candidates[4][3] = {{p0, p1, p2}, {p0, p3, p1}, {p0, p2, p3}, {p1, p3, p2}};
    Real bestDistanceSquared = std::numeric_limits<Real>::max();
    int bestFace = 0;
    Vec3 bestClosest{};
    for (int faceIndex = 0; faceIndex < 4; ++faceIndex) {
        Vec3 candidateClosest{};
        Real u = 0.0F;
        Real v = 0.0F;
        Real w = 0.0F;
        const Real distanceSquared =
            ClosestPointTriangle(candidates[faceIndex][0].v, candidates[faceIndex][1].v,
                                 candidates[faceIndex][2].v, candidateClosest, u, v, w);
        if (distanceSquared < bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            bestFace = faceIndex;
            bestClosest = candidateClosest;
        }
    }
    simplex.points[0] = candidates[bestFace][0];
    simplex.points[1] = candidates[bestFace][1];
    simplex.points[2] = candidates[bestFace][2];
    simplex.count = 3;
    return ReduceTriangle(simplex, closest);
}

[[nodiscard]] bool ReduceSimplex(Simplex3& simplex, Vec3& closest) noexcept {
    switch (simplex.count) {
    case 1:
        closest = simplex.points[0].v;
        return closest.LengthSquared() <= kGjkEpaTolerance * kGjkEpaTolerance;
    case 2:
        return ReduceSegment(simplex, closest);
    case 3:
        return ReduceTriangle(simplex, closest);
    case 4:
        return ReduceTetrahedron(simplex, closest);
    default:
        closest = Vec3{};
        return false;
    }
}

[[nodiscard]] bool GjkIntersect(const Shape3& shapeA, const Transform3& transformA,
                                const Shape3& shapeB, const Transform3& transformB,
                                Simplex3& simplex, int& iterations, Vec3& closestOutput) noexcept {
    iterations = 0;
    Vec3 initialDirection = transformB.Translation() - transformA.Translation();
    if (!IsFiniteVec3(initialDirection) || initialDirection.LengthSquared() <= kSegmentEpsilon) {
        initialDirection = Vec3{1.0F, 0.0F, 0.0F};
    }
    simplex.count = 1;
    simplex.points[0] = CsoSupport(shapeA, transformA, shapeB, transformB, initialDirection);
    Vec3 closest = simplex.points[0].v;
    closestOutput = closest;
    if (closest.LengthSquared() <= kGjkEpaTolerance * kGjkEpaTolerance) {
        return true;
    }
    Vec3 searchDirection = -closest;
    Vec3 previousSupport{};
    bool hasPreviousSupport = false;
    for (int iteration = 0; iteration < kGjkMaxIterations; ++iteration) {
        iterations = iteration + 1;
        const Real directionLength = searchDirection.Length();
        if (directionLength <= kGjkEpaTolerance) {
            return true;
        }
        const SupportPoint3 next =
            CsoSupport(shapeA, transformA, shapeB, transformB, searchDirection);
        const Real currentProjection = Dot(closest, searchDirection);
        const Real nextProjection = Dot(next.v, searchDirection);
        if (hasPreviousSupport &&
            (next.v - previousSupport).LengthSquared() <= kGjkDuplicateToleranceSquared) {
            // Repeated support direction without simplex progress (common on
            // smooth, nearly tangent contacts): let EPA resolve the depth from
            // the current simplex instead of cycling until the GJK cap.
            return true;
        }
        previousSupport = next.v;
        hasPreviousSupport = true;
        if (nextProjection <= currentProjection + kGjkProgressTolerance * directionLength) {
            closestOutput = closest;
            return false;
        }
        if (simplex.count >= 4) {
            return true;
        }
        simplex.points[static_cast<std::size_t>(simplex.count)] = next;
        ++simplex.count;
        const bool hit = ReduceSimplex(simplex, closest);
        closestOutput = closest;
        if (hit) {
            return true;
        }
        searchDirection = -closest;
        if (closest.LengthSquared() <= kGjkEpaTolerance * kGjkEpaTolerance) {
            return true;
        }
    }
    closestOutput = closest;
    return closest.LengthSquared() <= kGjkEpaTolerance * kGjkEpaTolerance;
}

struct EpaFace {
    std::uint32_t a = 0U;
    std::uint32_t b = 0U;
    std::uint32_t c = 0U;
    Vec3 normal{};
    Real distance = 0.0F;
};

[[nodiscard]] bool AddEpaFace(const std::array<SupportPoint3, kEpaMaxVertices>& vertices,
                              std::uint32_t a, std::uint32_t b, std::uint32_t c,
                              std::array<EpaFace, kEpaMaxFaces>& faces,
                              std::size_t& faceCount) noexcept {
    const Vec3& va = vertices[a].v;
    const Vec3& vb = vertices[b].v;
    const Vec3& vc = vertices[c].v;
    Vec3 normal = Cross(vb - va, vc - va);
    const Real length = normal.Length();
    if (length <= kSegmentEpsilon) {
        return true;
    }
    normal /= length;
    if (Dot(normal, va) < 0.0F) {
        std::swap(b, c);
        normal = -normal;
    }
    if (faceCount >= kEpaMaxFaces) {
        return false;
    }
    faces[faceCount] = EpaFace{a, b, c, normal, Dot(normal, va)};
    ++faceCount;
    return true;
}

[[nodiscard]] bool
BuildInitialEpaMesh(const Shape3& shapeA, const Transform3& transformA, const Shape3& shapeB,
                    const Transform3& transformB, const Simplex3& simplex,
                    std::array<SupportPoint3, kEpaMaxVertices>& vertices, std::size_t& vertexCount,
                    std::array<EpaFace, kEpaMaxFaces>& faces, std::size_t& faceCount) noexcept {
    std::array<SupportPoint3, kMaxHullVertices> cloud{};
    std::size_t cloudCount = 0U;
    const auto addPoint = [&cloud, &cloudCount](const SupportPoint3& point) noexcept {
        if (cloudCount < cloud.size()) {
            cloud[cloudCount++] = point;
        }
    };
    for (int i = 0; i < simplex.count; ++i) {
        addPoint(simplex.points[static_cast<std::size_t>(i)]);
    }
    const Vec3 directions[6] = {Vec3{1.0F, 0.0F, 0.0F}, Vec3{-1.0F, 0.0F, 0.0F},
                                Vec3{0.0F, 1.0F, 0.0F}, Vec3{0.0F, -1.0F, 0.0F},
                                Vec3{0.0F, 0.0F, 1.0F}, Vec3{0.0F, 0.0F, -1.0F}};
    for (const Vec3& direction : directions) {
        addPoint(CsoSupport(shapeA, transformA, shapeB, transformB, direction));
    }
    if (simplex.count == 3) {
        const Vec3 normal = Cross(simplex.points[1].v - simplex.points[0].v,
                                  simplex.points[2].v - simplex.points[0].v)
                                .NormalizedOrZero();
        if (normal.LengthSquared() > 0.0F) {
            addPoint(CsoSupport(shapeA, transformA, shapeB, transformB, normal));
            addPoint(CsoSupport(shapeA, transformA, shapeB, transformB, -normal));
        }
    } else if (simplex.count == 2) {
        const Vec3 axis = (simplex.points[1].v - simplex.points[0].v).NormalizedOrZero();
        if (axis.LengthSquared() > 0.0F) {
            const OrthonormalBasis3 basis = BuildOrthonormalBasis(axis);
            addPoint(CsoSupport(shapeA, transformA, shapeB, transformB, basis.tangent));
            addPoint(CsoSupport(shapeA, transformA, shapeB, transformB, -basis.tangent));
            addPoint(CsoSupport(shapeA, transformA, shapeB, transformB, basis.bitangent));
            addPoint(CsoSupport(shapeA, transformA, shapeB, transformB, -basis.bitangent));
        }
    }

    std::array<Vec3, kMaxHullVertices> cloudPositions{};
    for (int attempt = 0; attempt < 8; ++attempt) {
        for (std::size_t i = 0U; i < cloudCount; ++i) {
            cloudPositions[i] = cloud[i].v;
        }
        detail::HullMesh3 mesh{};
        if (!detail::BuildConvexHull3({cloudPositions.data(), cloudCount}, mesh)) {
            return false;
        }
        vertexCount = mesh.vertexCount;
        for (std::size_t i = 0U; i < mesh.vertexCount; ++i) {
            std::size_t nearest = 0U;
            Real nearestDistance = (cloud[0].v - mesh.vertices[i]).LengthSquared();
            for (std::size_t j = 1U; j < cloudCount; ++j) {
                const Real distance = (cloud[j].v - mesh.vertices[i]).LengthSquared();
                if (distance < nearestDistance) {
                    nearestDistance = distance;
                    nearest = j;
                }
            }
            vertices[i] = cloud[nearest];
        }
        faceCount = 0U;
        for (std::size_t i = 0U; i < mesh.faceCount; ++i) {
            const HullFace3& face = mesh.faces[i];
            const Vec3& va = vertices[face.a].v;
            const Vec3& vb = vertices[face.b].v;
            const Vec3& vc = vertices[face.c].v;
            Vec3 normal = Cross(vb - va, vc - va);
            const Real length = normal.Length();
            if (length <= kSegmentEpsilon) {
                continue;
            }
            normal /= length;
            if (faceCount >= kEpaMaxFaces) {
                return false;
            }
            // Preserve the hull's outward winding: the origin can still be
            // outside the initial hull, so AddEpaFace's origin-based
            // reorientation would invert visible faces.
            faces[faceCount] = EpaFace{face.a, face.b, face.c, normal, Dot(normal, va)};
            ++faceCount;
        }
        // Check whether the origin lies strictly enough inside every face.
        Real worstViolation = -std::numeric_limits<Real>::max();
        Vec3 worstNormal{};
        for (std::size_t fi = 0U; fi < faceCount; ++fi) {
            const Real violation = Dot(faces[fi].normal, -vertices[faces[fi].a].v);
            if (violation > worstViolation) {
                worstViolation = violation;
                worstNormal = faces[fi].normal;
            }
        }
        if (worstViolation <= kEpaInsideTolerance) {
            return true;
        }
        // Origin is outside the hull on this face's outward side: extend the
        // hull in that direction and rebuild.
        const SupportPoint3 extra = CsoSupport(shapeA, transformA, shapeB, transformB, worstNormal);
        if (cloudCount >= cloud.size()) {
            return false;
        }
        cloud[cloudCount++] = extra;
    }
    return false;
}

[[nodiscard]] CollisionResult3 CollideGjkEpa(const Shape3& shapeA, const Transform3& transformA,
                                             const Shape3& shapeB,
                                             const Transform3& transformB) noexcept {
    CollisionResult3 result{};
    Simplex3 simplex{};
    int gjkIterations = 0;
    Vec3 closest{};
    if (!GjkIntersect(shapeA, transformA, shapeB, transformB, simplex, gjkIterations, closest)) {
        // GJK also approximates the separation distance. Within the shared
        // contact tolerance report a zero-depth touching manifold so generic
        // and analytic paths classify grazing contact consistently.
        const Real separation = closest.Length();
        if (separation > kSegmentEpsilon && separation <= kContactTolerance) {
            const Vec3 normal = -closest / separation;
            const Vec3 surfaceA = SupportPoint(shapeA, transformA, normal);
            const Vec3 surfaceB = SupportPoint(shapeB, transformB, -normal);
            result.manifold = MakeSinglePointManifold(normal, (surfaceA + surfaceB) * 0.5F, 0.0F,
                                                      PackFeature3(FeatureKind3::Face, 0U));
            result.path = NarrowphasePath3::GjkEpa;
            result.gjkIterations =
                static_cast<std::uint8_t>(std::min(gjkIterations, kGjkMaxIterations));
        }
        return result;
    }
    result.gjkIterations = static_cast<std::uint8_t>(std::min(gjkIterations, kGjkMaxIterations));

    std::array<SupportPoint3, kEpaMaxVertices> vertices{};
    std::size_t vertexCount = 0U;
    std::array<EpaFace, kEpaMaxFaces> faces{};
    std::size_t faceCount = 0U;
    if (!BuildInitialEpaMesh(shapeA, transformA, shapeB, transformB, simplex, vertices, vertexCount,
                             faces, faceCount) ||
        faceCount < 4U) {
        return result;
    }

    int epaIterations = 0;
    bool hitCap = false;
    bool converged = false;
    std::array<bool, kEpaMaxFaces> visible{};
    struct Edge3 {
        std::uint32_t from = 0U;
        std::uint32_t to = 0U;
    };
    std::array<Edge3, 3U * kEpaMaxFaces> boundary{};
    std::array<EpaFace, kEpaMaxFaces> nextFaces{};

    for (int iteration = 0; iteration < kEpaMaxIterations; ++iteration) {
        epaIterations = iteration + 1;
        std::size_t bestIndex = 0U;
        for (std::size_t fi = 1U; fi < faceCount; ++fi) {
            if (faces[fi].distance < faces[bestIndex].distance) {
                bestIndex = fi;
            }
        }
        const EpaFace best = faces[bestIndex];
        const SupportPoint3 support =
            CsoSupport(shapeA, transformA, shapeB, transformB, best.normal);
        const Real supportDistance = Dot(support.v, best.normal);
        if (supportDistance - best.distance <= kEpaDistanceTolerance) {
            converged = true;
            break;
        }
        // A support point coincident with an existing hull vertex cannot
        // expand the polytope; treat it as converged instead of punching a
        // degenerate hole in the horizon mesh.
        bool duplicateVertex = false;
        for (std::size_t vi = 0U; vi < vertexCount; ++vi) {
            if ((vertices[vi].v - support.v).LengthSquared() <= kEpaDuplicateToleranceSquared) {
                duplicateVertex = true;
                break;
            }
        }
        if (duplicateVertex) {
            converged = true;
            break;
        }

        bool anyVisible = false;
        for (std::size_t fi = 0U; fi < faceCount; ++fi) {
            visible[fi] = Dot(faces[fi].normal, support.v) - faces[fi].distance > kEpaFaceTolerance;
            anyVisible = anyVisible || visible[fi];
        }
        if (!anyVisible) {
            converged = true;
            break;
        }

        std::size_t boundaryCount = 0U;
        for (std::size_t fi = 0U; fi < faceCount; ++fi) {
            if (!visible[fi]) {
                continue;
            }
            const EpaFace& face = faces[fi];
            const std::uint32_t from[3] = {face.a, face.b, face.c};
            const std::uint32_t to[3] = {face.b, face.c, face.a};
            for (std::size_t edge = 0U; edge < 3U; ++edge) {
                bool internal = false;
                for (std::size_t other = 0U; other < faceCount; ++other) {
                    if (other == fi || !visible[other]) {
                        continue;
                    }
                    const EpaFace& otherFace = faces[other];
                    const std::uint32_t otherFrom[3] = {otherFace.a, otherFace.b, otherFace.c};
                    const std::uint32_t otherTo[3] = {otherFace.b, otherFace.c, otherFace.a};
                    for (std::size_t otherEdge = 0U; otherEdge < 3U; ++otherEdge) {
                        if (otherFrom[otherEdge] == to[edge] && otherTo[otherEdge] == from[edge]) {
                            internal = true;
                            break;
                        }
                    }
                    if (internal) {
                        break;
                    }
                }
                if (!internal) {
                    if (boundaryCount >= boundary.size()) {
                        return result;
                    }
                    boundary[boundaryCount++] = Edge3{from[edge], to[edge]};
                }
            }
        }

        if (vertexCount >= kEpaMaxVertices) {
            hitCap = true;
            break;
        }
        const std::uint32_t newVertex = static_cast<std::uint32_t>(vertexCount);
        std::size_t nextCount = 0U;
        bool overflow = false;
        for (std::size_t fi = 0U; fi < faceCount; ++fi) {
            if (!visible[fi]) {
                if (nextCount >= kEpaMaxFaces) {
                    overflow = true;
                    break;
                }
                nextFaces[nextCount++] = faces[fi];
            }
        }
        if (!overflow) {
            vertices[vertexCount] = support;
            for (std::size_t bi = 0U; bi < boundaryCount; ++bi) {
                if (!AddEpaFace(vertices, boundary[bi].from, boundary[bi].to, newVertex, nextFaces,
                                nextCount)) {
                    overflow = true;
                    break;
                }
            }
        }
        if (overflow) {
            hitCap = true;
            break;
        }
        ++vertexCount;
        faces = nextFaces;
        faceCount = nextCount;
        if (faceCount < 4U) {
            return result;
        }
        if (iteration + 1 == kEpaMaxIterations) {
            hitCap = true;
        }
    }

    if (!converged && epaIterations >= kEpaMaxIterations) {
        hitCap = true;
    }

    std::size_t bestIndex = 0U;
    for (std::size_t fi = 1U; fi < faceCount; ++fi) {
        if (faces[fi].distance < faces[bestIndex].distance) {
            bestIndex = fi;
        }
    }
    const Real minimumDistance = faces[bestIndex].distance;

    // Recover witness points from the barycentric projection of the closest
    // CSO boundary point onto the best (or a coplanar tied) EPA face.
    bool haveWeights = false;
    Real bestMinimumWeight = -std::numeric_limits<Real>::max();
    std::uint32_t weightA = 0U;
    std::uint32_t weightB = 0U;
    std::uint32_t weightC = 0U;
    std::array<Real, 3> bestWeights{};
    for (std::size_t fi = 0U; fi < faceCount; ++fi) {
        if (faces[fi].distance > minimumDistance + kEpaDistanceTolerance) {
            continue;
        }
        const EpaFace& face = faces[fi];
        const Vec3& va = vertices[face.a].v;
        const Vec3& vb = vertices[face.b].v;
        const Vec3& vc = vertices[face.c].v;
        const Vec3 areaVector = Cross(vb - va, vc - va);
        const Vec3& normal = face.normal;
        const Real area = Dot(areaVector, normal);
        if (!std::isfinite(area) || std::fabs(area) <= kSimplexVolumeTolerance) {
            continue;
        }
        const Vec3 projected = normal * face.distance;
        const Real w0 = Dot(Cross(vb - projected, vc - projected), normal) / area;
        const Real w1 = Dot(Cross(vc - projected, va - projected), normal) / area;
        const Real w2 = 1.0F - w0 - w1;
        if (!std::isfinite(w0) || !std::isfinite(w1) || !std::isfinite(w2)) {
            continue;
        }
        const Real minimumWeight = std::min(w0, std::min(w1, w2));
        if (!haveWeights || minimumWeight > bestMinimumWeight) {
            haveWeights = true;
            bestMinimumWeight = minimumWeight;
            weightA = face.a;
            weightB = face.b;
            weightC = face.c;
            bestWeights = {w0, w1, w2};
        }
    }

    Vec3 normal = faces[bestIndex].normal;
    Real depth = std::max(0.0F, faces[bestIndex].distance);
    if (!IsFiniteVec3(normal) || normal.LengthSquared() <= 0.0F) {
        normal = (transformB.Translation() - transformA.Translation()).NormalizedOrZero();
        if (normal.LengthSquared() <= 0.0F) {
            normal = Vec3{1.0F, 0.0F, 0.0F};
        }
    }
    if (!std::isfinite(depth)) {
        depth = 0.0F;
    }

    Vec3 contactPoint{};
    bool haveContactPoint = false;
    if (haveWeights) {
        Real w0 = std::clamp(bestWeights[0], 0.0F, 1.0F);
        Real w1 = std::clamp(bestWeights[1], 0.0F, 1.0F);
        Real w2 = std::clamp(bestWeights[2], 0.0F, 1.0F);
        const Real sum = w0 + w1 + w2;
        if (sum > kSimplexVolumeTolerance && std::isfinite(sum)) {
            const Real inverseSum = 1.0F / sum;
            w0 *= inverseSum;
            w1 *= inverseSum;
            w2 *= inverseSum;
            const SupportPoint3& p0 = vertices[weightA];
            const SupportPoint3& p1 = vertices[weightB];
            const SupportPoint3& p2 = vertices[weightC];
            const Vec3 witnessA = p0.a * w0 + p1.a * w1 + p2.a * w2;
            const Vec3 witnessB = p0.b * w0 + p1.b * w1 + p2.b * w2;
            const Vec3 candidate = (witnessA + witnessB) * 0.5F;
            if (IsFiniteVec3(candidate)) {
                contactPoint = candidate;
                haveContactPoint = true;
            }
        }
    }
    if (!haveContactPoint) {
        const Vec3 surfaceA = SupportPoint(shapeA, transformA, normal);
        const Vec3 surfaceB = SupportPoint(shapeB, transformB, -normal);
        contactPoint = (surfaceA + surfaceB) * 0.5F;
    }
    result.manifold =
        MakeSinglePointManifold(normal, contactPoint, depth, PackFeature3(FeatureKind3::Face, 0U));
    result.path = NarrowphasePath3::GjkEpa;
    result.epaIterations = static_cast<std::uint8_t>(std::min(epaIterations, kEpaMaxIterations));
    result.epaHitIterationCap = hitCap;
    return result;
}

// ---------------------------------------------------------------------------
// Capsule-box analytic path (falls back to GJK/EPA when the center segment
// intersects the box)
// ---------------------------------------------------------------------------

[[nodiscard]] CollisionResult3 CollideCapsuleBox(const Shape3& capsuleShape,
                                                 const Transform3& capsuleTransform,
                                                 const Shape3& boxShape,
                                                 const Transform3& boxTransform) noexcept {
    const Real radius = capsuleShape.capsule.radius;
    const Real halfHeight = capsuleShape.capsule.halfHeight;
    const Vec3 axis = capsuleTransform.TransformVector(Vec3{0.0F, halfHeight, 0.0F});
    const Vec3 worldA = capsuleTransform.Translation() - axis;
    const Vec3 worldB = capsuleTransform.Translation() + axis;
    const Vec3 localA = boxTransform.InverseTransformPoint(worldA);
    const Vec3 localB = boxTransform.InverseTransformPoint(worldB);
    const Vec3& halfExtents = boxShape.box.halfExtents;
    Vec3 closestLinePoint{};
    const Real distanceSquared = ClosestSegmentAabb(localA, localB, halfExtents, closestLinePoint);
    if (distanceSquared <= kGjkEpaTolerance * kGjkEpaTolerance) {
        return CollideGjkEpa(capsuleShape, capsuleTransform, boxShape, boxTransform);
    }
    const Real distance = std::sqrt(distanceSquared);
    if (distance > radius + kContactTolerance) {
        return CollisionResult3{};
    }
    const Vec3 clamped{std::clamp(closestLinePoint.x, -halfExtents.x, halfExtents.x),
                       std::clamp(closestLinePoint.y, -halfExtents.y, halfExtents.y),
                       std::clamp(closestLinePoint.z, -halfExtents.z, halfExtents.z)};
    const Vec3 difference = closestLinePoint - clamped;
    const Vec3 localNormal = -difference / distance;
    const Real penetration = std::max(0.0F, radius - distance);
    const Vec3 capsuleSurfaceLocal = closestLinePoint + localNormal * radius;
    const Vec3 pointLocal = (capsuleSurfaceLocal + clamped) * 0.5F;
    const Vec3 worldNormal = boxTransform.TransformVector(localNormal).NormalizedOrZero();
    const Vec3 worldPoint = boxTransform.TransformPoint(pointLocal);
    return AnalyticResult(MakeSinglePointManifold(worldNormal, worldPoint, penetration,
                                                  PackFeature3(FeatureKind3::Face, 0U)));
}

// ---------------------------------------------------------------------------
// Box-box SAT + face clipping (up to four contact points)
// ---------------------------------------------------------------------------

struct BoxGeometry {
    Vec3 center{};
    Vec3 axes[3]{};
    Vec3 halfExtents{};
};

[[nodiscard]] BoxGeometry MakeBoxGeometry(const Shape3& shape,
                                          const Transform3& transform) noexcept {
    BoxGeometry box{};
    box.center = transform.Translation();
    const Mat3 rotation = transform.Rotation().ToMat3();
    box.axes[0] = rotation.columns[0];
    box.axes[1] = rotation.columns[1];
    box.axes[2] = rotation.columns[2];
    box.halfExtents = shape.box.halfExtents;
    return box;
}

[[nodiscard]] Real BoxProjectionRadius(const BoxGeometry& box, const Vec3& axis) noexcept {
    return std::fabs(Dot(box.axes[0], axis)) * box.halfExtents.x +
           std::fabs(Dot(box.axes[1], axis)) * box.halfExtents.y +
           std::fabs(Dot(box.axes[2], axis)) * box.halfExtents.z;
}

struct ClipPlane {
    Vec3 axis{};
    Real bound = 0.0F;
    bool keepGreater = true;
};

[[nodiscard]] int ClipPolygonAgainstPlane(const std::array<Vec3, 16>& input, int inputCount,
                                          const ClipPlane& plane, const Vec3& referenceCenter,
                                          std::array<Vec3, 16>& output) noexcept {
    if (inputCount <= 0) {
        return 0;
    }
    int outputCount = 0;
    const auto valueOf = [&](const Vec3& point) noexcept {
        const Real coordinate = Dot(point - referenceCenter, plane.axis);
        return plane.keepGreater ? coordinate - plane.bound : plane.bound - coordinate;
    };
    Vec3 previous = input[static_cast<std::size_t>(inputCount - 1)];
    // Measure distance to the shifted inside boundary (value == -tolerance)
    // so the classification threshold and interpolation boundary agree;
    // mixing raw zero with a tolerance-shifted test extrapolates far away
    // for near-boundary edges.
    Real previousValue = valueOf(previous) + kContactTolerance;
    bool previousInside = previousValue >= 0.0F;
    for (int i = 0; i < inputCount; ++i) {
        const Vec3 current = input[static_cast<std::size_t>(i)];
        const Real currentValue = valueOf(current) + kContactTolerance;
        const bool currentInside = currentValue >= 0.0F;
        if (currentInside != previousInside) {
            const Real denominator = previousValue - currentValue;
            if (std::fabs(denominator) > 1.0e-8F) {
                const Real t = previousValue / denominator;
                if (outputCount < 16) {
                    output[static_cast<std::size_t>(outputCount++)] =
                        previous + (current - previous) * t;
                }
            }
        }
        if (currentInside && outputCount < 16) {
            output[static_cast<std::size_t>(outputCount++)] = current;
        }
        previous = current;
        previousValue = currentValue;
        previousInside = currentInside;
    }
    return outputCount;
}

[[nodiscard]] int ClipFaceContact(const BoxGeometry& referenceBox, const Vec3& referenceNormal,
                                  const BoxGeometry& incidentBox, std::uint32_t& outRefAxis,
                                  std::uint32_t& outIncAxis, std::array<Vec3, 16>& outPoints,
                                  std::array<Real, 16>& outSeparations) noexcept {
    int refAxis = 0;
    Real bestAlignment = -1.0F;
    for (int axis = 0; axis < 3; ++axis) {
        const Real alignment = Dot(referenceBox.axes[axis], referenceNormal);
        if (std::fabs(alignment) > bestAlignment) {
            bestAlignment = std::fabs(alignment);
            refAxis = axis;
        }
    }
    Real refSign = Dot(referenceBox.axes[refAxis], referenceNormal) >= 0.0F ? 1.0F : -1.0F;
    Vec3 refFaceNormal = referenceBox.axes[refAxis] * refSign;
    const Real refHalf =
        refAxis == 0 ? referenceBox.halfExtents.x
                     : (refAxis == 1 ? referenceBox.halfExtents.y : referenceBox.halfExtents.z);
    const Vec3 refCenter = referenceBox.center + refFaceNormal * refHalf;

    int incAxis = 0;
    bestAlignment = -1.0F;
    for (int axis = 0; axis < 3; ++axis) {
        const Real alignment = std::fabs(Dot(incidentBox.axes[axis], refFaceNormal));
        if (alignment > bestAlignment) {
            bestAlignment = alignment;
            incAxis = axis;
        }
    }
    Real incSign = Dot(incidentBox.axes[incAxis], refFaceNormal) > 0.0F ? -1.0F : 1.0F;
    const Vec3 incFaceNormal = incidentBox.axes[incAxis] * incSign;
    const Real incHalf =
        incAxis == 0 ? incidentBox.halfExtents.x
                     : (incAxis == 1 ? incidentBox.halfExtents.y : incidentBox.halfExtents.z);
    const Vec3 incCenter = incidentBox.center + incFaceNormal * incHalf;

    const int sideAxes[2] = {(refAxis + 1) % 3, (refAxis + 2) % 3};
    const Real sideHalves[2] = {sideAxes[0] == 0 ? referenceBox.halfExtents.x
                                                 : (sideAxes[0] == 1 ? referenceBox.halfExtents.y
                                                                     : referenceBox.halfExtents.z),
                                sideAxes[1] == 0 ? referenceBox.halfExtents.x
                                                 : (sideAxes[1] == 1 ? referenceBox.halfExtents.y
                                                                     : referenceBox.halfExtents.z)};

    const int incSideAxes[2] = {(incAxis + 1) % 3, (incAxis + 2) % 3};
    const Real incSideHalves[2] = {
        incSideAxes[0] == 0
            ? incidentBox.halfExtents.x
            : (incSideAxes[0] == 1 ? incidentBox.halfExtents.y : incidentBox.halfExtents.z),
        incSideAxes[1] == 0
            ? incidentBox.halfExtents.x
            : (incSideAxes[1] == 1 ? incidentBox.halfExtents.y : incidentBox.halfExtents.z)};

    const Vec3 incU = incidentBox.axes[incSideAxes[0]];
    const Vec3 incV = incidentBox.axes[incSideAxes[1]];
    std::array<Vec3, 16> polygon{};
    polygon[0] = incCenter + incU * incSideHalves[0] + incV * incSideHalves[1];
    polygon[1] = incCenter - incU * incSideHalves[0] + incV * incSideHalves[1];
    polygon[2] = incCenter - incU * incSideHalves[0] - incV * incSideHalves[1];
    polygon[3] = incCenter + incU * incSideHalves[0] - incV * incSideHalves[1];
    int polygonCount = 4;

    std::array<Vec3, 16> scratch{};
    for (int side = 0; side < 2; ++side) {
        const Vec3 sideAxis = referenceBox.axes[sideAxes[side]];
        const Real sideHalf = sideHalves[side];
        const ClipPlane lower{sideAxis, -sideHalf, true};
        const ClipPlane upper{sideAxis, sideHalf, false};
        if (side % 2 == 0) {
            polygonCount =
                ClipPolygonAgainstPlane(polygon, polygonCount, lower, refCenter, scratch);
            polygon = scratch;
            polygonCount =
                ClipPolygonAgainstPlane(polygon, polygonCount, upper, refCenter, scratch);
            polygon = scratch;
        } else {
            polygonCount =
                ClipPolygonAgainstPlane(polygon, polygonCount, lower, refCenter, scratch);
            polygon = scratch;
            polygonCount =
                ClipPolygonAgainstPlane(polygon, polygonCount, upper, refCenter, scratch);
            polygon = scratch;
        }
    }

    int outputCount = 0;
    for (int i = 0; i < polygonCount && outputCount < 16; ++i) {
        const Vec3& point = polygon[static_cast<std::size_t>(i)];
        const Real separation = Dot(point - refCenter, refFaceNormal);
        if (separation > kContactTolerance) {
            continue;
        }
        outPoints[static_cast<std::size_t>(outputCount)] = point;
        outSeparations[static_cast<std::size_t>(outputCount)] = separation;
        ++outputCount;
    }
    outRefAxis = static_cast<std::uint32_t>(refAxis);
    outIncAxis = static_cast<std::uint32_t>(incAxis);
    return outputCount;
}

[[nodiscard]] ContactManifold3 CollideBoxBox(const Shape3& shapeA, const Transform3& transformA,
                                             const Shape3& shapeB,
                                             const Transform3& transformB) noexcept {
    const BoxGeometry boxA = MakeBoxGeometry(shapeA, transformA);
    const BoxGeometry boxB = MakeBoxGeometry(shapeB, transformB);
    const Vec3 centerDelta = boxB.center - boxA.center;

    enum class AxisSource : std::uint8_t { FaceA, FaceB, Edge };
    Real bestOverlap = std::numeric_limits<Real>::max();
    Vec3 bestAxis{1.0F, 0.0F, 0.0F};
    AxisSource bestSource = AxisSource::FaceA;
    int bestIndex = 0;
    bool found = false;
    bool separated = false;

    const auto testAxis = [&](const Vec3& candidate, AxisSource source, int index) noexcept {
        const Real lengthSquared = candidate.LengthSquared();
        if (lengthSquared <= 1.0e-8F) {
            return;
        }
        const Vec3 axis = candidate / std::sqrt(lengthSquared);
        const Real signedDistance = Dot(centerDelta, axis);
        const Real overlap = BoxProjectionRadius(boxA, axis) + BoxProjectionRadius(boxB, axis) -
                             std::fabs(signedDistance);
        if (overlap < -kContactTolerance) {
            separated = true;
            return;
        }
        if (!found || overlap < bestOverlap - kBoxBoxAxisTieTolerance) {
            found = true;
            bestOverlap = overlap;
            bestAxis = signedDistance >= 0.0F ? axis : -axis;
            bestSource = source;
            bestIndex = index;
        }
    };

    for (int axis = 0; axis < 3 && !separated; ++axis) {
        testAxis(boxA.axes[axis], AxisSource::FaceA, axis);
    }
    for (int axis = 0; axis < 3 && !separated; ++axis) {
        testAxis(boxB.axes[axis], AxisSource::FaceB, axis);
    }
    for (int a = 0; a < 3 && !separated; ++a) {
        for (int b = 0; b < 3 && !separated; ++b) {
            testAxis(Cross(boxA.axes[a], boxB.axes[b]), AxisSource::Edge, a * 3 + b);
        }
    }
    if (separated || !found) {
        return ContactManifold3{};
    }
    bestAxis = bestAxis.NormalizedOrZero();
    if (bestAxis.LengthSquared() <= 0.0F) {
        return ContactManifold3{};
    }

    if (bestSource == AxisSource::Edge) {
        const Vec3 surfaceA = SupportPoint(shapeA, transformA, bestAxis);
        const Vec3 surfaceB = SupportPoint(shapeB, transformB, -bestAxis);
        const Real penetration = std::max(0.0F, bestOverlap);
        return MakeSinglePointManifold(
            bestAxis, (surfaceA + surfaceB) * 0.5F, penetration,
            PackFeature3(FeatureKind3::Edge, static_cast<std::uint32_t>(bestIndex)));
    }

    std::array<Vec3, 16> clippedPoints{};
    std::array<Real, 16> separations{};
    std::uint32_t refAxis = 0U;
    std::uint32_t incAxis = 0U;
    int clippedCount = 0;
    if (bestSource == AxisSource::FaceA) {
        clippedCount =
            ClipFaceContact(boxA, bestAxis, boxB, refAxis, incAxis, clippedPoints, separations);
    } else {
        clippedCount =
            ClipFaceContact(boxB, -bestAxis, boxA, refAxis, incAxis, clippedPoints, separations);
    }

    if (clippedCount <= 0) {
        const Vec3 surfaceA = SupportPoint(shapeA, transformA, bestAxis);
        const Vec3 surfaceB = SupportPoint(shapeB, transformB, -bestAxis);
        return MakeSinglePointManifold(bestAxis, (surfaceA + surfaceB) * 0.5F,
                                       std::max(0.0F, bestOverlap),
                                       PackFeature3(FeatureKind3::Face, 0U));
    }

    std::array<int, 4> selectedIndices{};
    int selectedCount = 0;
    if (clippedCount <= 4) {
        for (int i = 0; i < clippedCount; ++i) {
            selectedIndices[static_cast<std::size_t>(selectedCount++)] = i;
        }
    } else {
        for (int slot = 0; slot < 4; ++slot) {
            const Real fraction = static_cast<Real>(slot) / 3.0F;
            const int index =
                static_cast<int>(std::lround(fraction * static_cast<Real>(clippedCount - 1)));
            selectedIndices[static_cast<std::size_t>(selectedCount++)] = index;
        }
    }

    ContactManifold3 manifold{};
    manifold.normal = bestAxis;
    for (int slot = 0; slot < selectedCount; ++slot) {
        const int sourceIndex = selectedIndices[static_cast<std::size_t>(slot)];
        const Vec3& incidentPoint = clippedPoints[static_cast<std::size_t>(sourceIndex)];
        const Real separation = separations[static_cast<std::size_t>(sourceIndex)];
        const Real penetration = std::max(0.0F, -separation);
        const Vec3 contactPoint = incidentPoint - bestAxis * (separation * 0.5F);
        const std::uint32_t packedFeature = ((static_cast<std::uint32_t>(slot) & 7U) << 4U) |
                                            ((incAxis & 3U) << 2U) | (refAxis & 3U);
        manifold.points[static_cast<std::size_t>(slot)] = MakeContactPoint(
            contactPoint, penetration, PackFeature3(FeatureKind3::Face, packedFeature));
        ++manifold.pointCount;
    }
    return manifold;
}

// ---------------------------------------------------------------------------
// Canonical dispatch
// ---------------------------------------------------------------------------

[[nodiscard]] CollisionResult3 CollideCanonical(const Shape3& shapeA, const Transform3& transformA,
                                                const Shape3& shapeB,
                                                const Transform3& transformB) noexcept {
    using enum Shape3Type;
    if (shapeA.type == Sphere && shapeB.type == Sphere) {
        return AnalyticResult(CollideSphereSphere(shapeA, transformA, shapeB, transformB));
    }
    if (shapeA.type == Sphere && shapeB.type == Capsule) {
        return AnalyticResult(CollideSphereCapsule(shapeA, transformA, shapeB, transformB));
    }
    if (shapeA.type == Sphere && shapeB.type == Box) {
        return AnalyticResult(CollideSphereBox(shapeA, transformA, shapeB, transformB));
    }
    if (shapeA.type == Capsule && shapeB.type == Capsule) {
        return AnalyticResult(CollideCapsuleCapsule(shapeA, transformA, shapeB, transformB));
    }
    if (shapeA.type == Capsule && shapeB.type == Box) {
        return CollideCapsuleBox(shapeA, transformA, shapeB, transformB);
    }
    if (shapeA.type == Box && shapeB.type == Box) {
        return AnalyticResult(CollideBoxBox(shapeA, transformA, shapeB, transformB));
    }
    return CollideGjkEpa(shapeA, transformA, shapeB, transformB);
}

} // namespace

CollisionResult3 CollideDetailed(const Shape3& shapeA, const Transform3& transformA,
                                 const Shape3& shapeB, const Transform3& transformB) noexcept {
    CollisionResult3 result{};
    if (!IsValidShape3(shapeA) || !IsValidShape3(shapeB) || !IsFiniteTransform(transformA) ||
        !IsFiniteTransform(transformB)) {
        return result;
    }
    const bool flipped = CompareShapeKeys(shapeA, transformA, shapeB, transformB) > 0;
    if (flipped) {
        result = CollideCanonical(shapeB, transformB, shapeA, transformA);
    } else {
        result = CollideCanonical(shapeA, transformA, shapeB, transformB);
    }
    if (flipped && result.manifold.IsTouching()) {
        result.manifold.normal = -result.manifold.normal;
    }
    return result;
}

ContactManifold3 Collide(const Shape3& shapeA, const Transform3& transformA, const Shape3& shapeB,
                         const Transform3& transformB) noexcept {
    return CollideDetailed(shapeA, transformA, shapeB, transformB).manifold;
}

} // namespace vectors
