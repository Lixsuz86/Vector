#include "ccd3d.hpp"

#include "vectors/collision/narrowphase3d.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace vectors::detail {

namespace {

constexpr Real kCcd3dRelativeEpsilonSquared = 1.0e-12F; // (1e-6 m)^2
constexpr Real kCcd3dGjkTolerance = 1.0e-5F;            // 10 micrometres
constexpr Real kCcd3dGjkToleranceSquared = kCcd3dGjkTolerance * kCcd3dGjkTolerance;
constexpr Real kCcd3dGjkProgressTolerance = 1.0e-6F;
constexpr Real kCcd3dGjkDuplicateToleranceSquared = 1.0e-12F; // (1e-6 m)^2
constexpr Real kCcd3dHitDistance = 1.0e-5F;
constexpr Real kCcd3dNormalEpsilon = 1.0e-8F;
constexpr Real kCcd3dMinimumClosingDisplacement = 1.0e-7F;
constexpr Real kCcd3dSimplexBaryTolerance = 1.0e-6F;
constexpr Real kCcd3dSimplexInsideTolerance = 1.0e-5F;
constexpr Real kCcd3dSimplexVolumeTolerance = 1.0e-12F;
constexpr Real kCcd3dFractionTolerance = 1.0e-6F;
constexpr int kCcd3dMaxAdvanceIterations = 64;
constexpr int kCcd3dMaxGjkIterations = 40;

struct Simplex3D {
    Vec3 points[4]{};
    int count = 0;
};

[[nodiscard]] bool IsFiniteVec3(const Vec3& value) noexcept {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

/// Closest point on triangle abc to `query`, with barycentric weights (u, v, w)
/// for (a, b, c). Works for arbitrary query points, not only the origin.
[[nodiscard]] Real ClosestPointTriangleToPoint(const Vec3& a, const Vec3& b, const Vec3& c,
                                               const Vec3& query, Vec3& outClosest, Real& outU,
                                               Real& outV, Real& outW) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = query - a;
    const Real d1 = Dot(ab, ap);
    const Real d2 = Dot(ac, ap);
    if (d1 <= 0.0F && d2 <= 0.0F) {
        outClosest = a;
        outU = 1.0F;
        outV = 0.0F;
        outW = 0.0F;
        return (query - a).LengthSquared();
    }

    const Vec3 bp = query - b;
    const Real d3 = Dot(ab, bp);
    const Real d4 = Dot(ac, bp);
    if (d3 >= 0.0F && d4 <= d3) {
        outClosest = b;
        outU = 0.0F;
        outV = 1.0F;
        outW = 0.0F;
        return (query - b).LengthSquared();
    }

    const Real vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0F && d1 >= 0.0F && d3 <= 0.0F) {
        const Real denominator = d1 - d3;
        const Real v = denominator > 0.0F ? d1 / denominator : 0.0F;
        outClosest = a + ab * v;
        outU = 1.0F - v;
        outV = v;
        outW = 0.0F;
        return (query - outClosest).LengthSquared();
    }

    const Vec3 cp = query - c;
    const Real d5 = Dot(ab, cp);
    const Real d6 = Dot(ac, cp);
    if (d6 >= 0.0F && d5 <= d6) {
        outClosest = c;
        outU = 0.0F;
        outV = 0.0F;
        outW = 1.0F;
        return (query - c).LengthSquared();
    }

    const Real vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0F && d2 >= 0.0F && d6 <= 0.0F) {
        const Real denominator = d2 - d6;
        const Real w = denominator > 0.0F ? d2 / denominator : 0.0F;
        outClosest = a + ac * w;
        outU = 1.0F - w;
        outV = 0.0F;
        outW = w;
        return (query - outClosest).LengthSquared();
    }

    const Real va = d3 * d6 - d5 * d4;
    if (va <= 0.0F && (d4 - d3) >= 0.0F && (d5 - d6) >= 0.0F) {
        const Real denominator = (d4 - d3) + (d5 - d6);
        const Real w = denominator > 0.0F ? (d4 - d3) / denominator : 0.0F;
        outClosest = b + (c - b) * w;
        outU = 0.0F;
        outV = 1.0F - w;
        outW = w;
        return (query - outClosest).LengthSquared();
    }

    const Real sum = va + vb + vc;
    if (sum <= 0.0F) {
        outClosest = a;
        outU = 1.0F;
        outV = 0.0F;
        outW = 0.0F;
        return (query - a).LengthSquared();
    }
    const Real inverseSum = 1.0F / sum;
    const Real v = vb * inverseSum;
    const Real w = vc * inverseSum;
    outClosest = a + ab * v + ac * w;
    outU = 1.0F - v - w;
    outV = v;
    outW = w;
    return (query - outClosest).LengthSquared();
}

void ReduceTriangleSimplex(Simplex3D& simplex, Real u, Real v, Real w, Vec3& closest) noexcept {
    const Vec3 p0 = simplex.points[0];
    const Vec3 p1 = simplex.points[1];
    const Vec3 p2 = simplex.points[2];
    if (u > kCcd3dSimplexBaryTolerance && v > kCcd3dSimplexBaryTolerance &&
        w > kCcd3dSimplexBaryTolerance) {
        simplex.points[0] = p0;
        simplex.points[1] = p1;
        simplex.points[2] = p2;
        simplex.count = 3;
    } else if (v > kCcd3dSimplexBaryTolerance && w > kCcd3dSimplexBaryTolerance) {
        simplex.points[0] = p1;
        simplex.points[1] = p2;
        simplex.count = 2;
    } else if (u > kCcd3dSimplexBaryTolerance && w > kCcd3dSimplexBaryTolerance) {
        simplex.points[0] = p0;
        simplex.points[1] = p2;
        simplex.count = 2;
    } else if (u > kCcd3dSimplexBaryTolerance && v > kCcd3dSimplexBaryTolerance) {
        simplex.points[0] = p0;
        simplex.points[1] = p1;
        simplex.count = 2;
    } else if (u >= v && u >= w) {
        simplex.points[0] = p0;
        simplex.count = 1;
    } else if (v >= w) {
        simplex.points[0] = p1;
        simplex.count = 1;
    } else {
        simplex.points[0] = p2;
        simplex.count = 1;
    }
    if (simplex.count == 2) {
        const Vec3 segment = simplex.points[1] - simplex.points[0];
        const Real lengthSquared = segment.LengthSquared();
        if (lengthSquared > kCcd3dRelativeEpsilonSquared) {
            const Real t =
                std::clamp(Dot(closest - simplex.points[0], segment) / lengthSquared, 0.0F, 1.0F);
            if (t <= kCcd3dSimplexBaryTolerance) {
                simplex.count = 1;
            } else if (t >= 1.0F - kCcd3dSimplexBaryTolerance) {
                simplex.points[0] = simplex.points[1];
                simplex.count = 1;
            }
        }
    }
}

/// Reduces the simplex to the smallest subset supporting `closest`. Returns
/// true when the query lies inside the simplex tetrahedron.
[[nodiscard]] bool ReduceSimplex(Simplex3D& simplex, const Vec3& query, Vec3& closest) noexcept {
    switch (simplex.count) {
    case 1:
        closest = simplex.points[0];
        return false;
    case 2: {
        const Vec3 p0 = simplex.points[0];
        const Vec3 p1 = simplex.points[1];
        const Vec3 segment = p1 - p0;
        const Real lengthSquared = segment.LengthSquared();
        if (lengthSquared <= kCcd3dRelativeEpsilonSquared) {
            simplex.points[0] = p0;
            simplex.count = 1;
            closest = p0;
            return false;
        }
        const Real t = std::clamp(Dot(query - p0, segment) / lengthSquared, 0.0F, 1.0F);
        closest = p0 + segment * t;
        if (t <= kCcd3dSimplexBaryTolerance) {
            simplex.points[0] = p0;
            simplex.count = 1;
        } else if (t >= 1.0F - kCcd3dSimplexBaryTolerance) {
            simplex.points[0] = p1;
            simplex.count = 1;
        }
        return false;
    }
    case 3: {
        Real u = 0.0F;
        Real v = 0.0F;
        Real w = 0.0F;
        const Real distanceSquared = ClosestPointTriangleToPoint(
            simplex.points[0], simplex.points[1], simplex.points[2], query, closest, u, v, w);
        ReduceTriangleSimplex(simplex, u, v, w, closest);
        return distanceSquared <= kCcd3dGjkToleranceSquared;
    }
    case 4: {
        const Vec3 p0 = simplex.points[0];
        const Vec3 p1 = simplex.points[1];
        const Vec3 p2 = simplex.points[2];
        const Vec3 p3 = simplex.points[3];
        const Vec3 e1 = p1 - p0;
        const Vec3 e2 = p2 - p0;
        const Vec3 e3 = p3 - p0;
        const Vec3 q = query - p0;
        Real determinant = Dot(e1, Cross(e2, e3));
        if (std::fabs(determinant) > kCcd3dSimplexVolumeTolerance) {
            Real u = Dot(q, Cross(e2, e3));
            Real v = Dot(e1, Cross(q, e3));
            Real w = Dot(e1, Cross(e2, q));
            if (determinant < 0.0F) {
                determinant = -determinant;
                u = -u;
                v = -v;
                w = -w;
            }
            const Real inverse = 1.0F / determinant;
            u *= inverse;
            v *= inverse;
            w *= inverse;
            if (u >= -kCcd3dSimplexInsideTolerance && v >= -kCcd3dSimplexInsideTolerance &&
                w >= -kCcd3dSimplexInsideTolerance &&
                u + v + w <= 1.0F + kCcd3dSimplexInsideTolerance) {
                simplex.points[0] = p0;
                simplex.points[1] = p1;
                simplex.points[2] = p2;
                simplex.points[3] = p3;
                simplex.count = 4;
                closest = query;
                return true;
            }
        }

        const Vec3 faces[4][3] = {{p0, p1, p2}, {p0, p3, p1}, {p0, p2, p3}, {p1, p3, p2}};
        Real bestDistanceSquared = std::numeric_limits<Real>::max();
        int bestFace = 0;
        for (int faceIndex = 0; faceIndex < 4; ++faceIndex) {
            Vec3 candidateClosest{};
            Real u = 0.0F;
            Real v = 0.0F;
            Real w = 0.0F;
            const Real distanceSquared =
                ClosestPointTriangleToPoint(faces[faceIndex][0], faces[faceIndex][1],
                                            faces[faceIndex][2], query, candidateClosest, u, v, w);
            if (distanceSquared < bestDistanceSquared) {
                bestDistanceSquared = distanceSquared;
                bestFace = faceIndex;
            }
        }
        simplex.points[0] = faces[bestFace][0];
        simplex.points[1] = faces[bestFace][1];
        simplex.points[2] = faces[bestFace][2];
        simplex.count = 3;
        Real u = 0.0F;
        Real v = 0.0F;
        Real w = 0.0F;
        const Real distanceSquared = ClosestPointTriangleToPoint(
            simplex.points[0], simplex.points[1], simplex.points[2], query, closest, u, v, w);
        ReduceTriangleSimplex(simplex, u, v, w, closest);
        return distanceSquared <= kCcd3dGjkToleranceSquared;
    }
    default:
        closest = query;
        return true;
    }
}

[[nodiscard]] Vec3 CsoSupport(const Shape3& shapeA, const Transform3& transformA,
                              const Shape3& shapeB, const Transform3& transformB,
                              const Vec3& direction) noexcept {
    const Vec3 pointA = SupportPoint(shapeA, transformA, -direction);
    const Vec3 pointB = SupportPoint(shapeB, transformB, direction);
    return pointB - pointA;
}

/// Computes the closest point of the configuration-space obstacle C = B - A to
/// `query` using GJK distance. Returns true when `query` is inside or within
/// kCcd3dGjkTolerance of C. `closest` is valid in both cases.
[[nodiscard]] bool GjkClosestPoint(const Shape3& shapeA, const Transform3& transformA,
                                   const Shape3& shapeB, const Transform3& transformB,
                                   const Vec3& query, Vec3& closest) noexcept {
    Vec3 guess = query - (transformB.Translation() - transformA.Translation());
    if (guess.LengthSquared() <= kCcd3dRelativeEpsilonSquared) {
        guess = Vec3{1.0F, 0.0F, 0.0F};
    }
    Simplex3D simplex{};
    simplex.count = 1;
    simplex.points[0] = CsoSupport(shapeA, transformA, shapeB, transformB, guess);
    Vec3 v = simplex.points[0];

    for (int iteration = 0; iteration < kCcd3dMaxGjkIterations; ++iteration) {
        const Vec3 d = query - v;
        const Real distanceSquared = d.LengthSquared();
        if (distanceSquared <= kCcd3dGjkToleranceSquared) {
            closest = query;
            return true;
        }
        const Vec3 w = CsoSupport(shapeA, transformA, shapeB, transformB, d);
        const Real progress = Dot(d, w - v);
        const Real distance = std::sqrt(distanceSquared);
        if (progress <= kCcd3dGjkProgressTolerance * distance) {
            closest = v;
            return false;
        }
        bool duplicate = false;
        for (int i = 0; i < simplex.count; ++i) {
            if ((w - simplex.points[static_cast<std::size_t>(i)]).LengthSquared() <=
                kCcd3dGjkDuplicateToleranceSquared) {
                duplicate = true;
                break;
            }
        }
        if (duplicate || simplex.count >= 4) {
            closest = v;
            return false;
        }
        simplex.points[static_cast<std::size_t>(simplex.count)] = w;
        ++simplex.count;
        const bool inside = ReduceSimplex(simplex, query, v);
        closest = v;
        if (inside) {
            return true;
        }
    }
    closest = v;
    return (query - v).LengthSquared() <= kCcd3dGjkToleranceSquared;
}

[[nodiscard]] AABB3 SweptAabb(const AABB3& start, const Vec3& displacement) noexcept {
    const Vec3 deltaMin{std::min(displacement.x, 0.0F), std::min(displacement.y, 0.0F),
                        std::min(displacement.z, 0.0F)};
    const Vec3 deltaMax{std::max(displacement.x, 0.0F), std::max(displacement.y, 0.0F),
                        std::max(displacement.z, 0.0F)};
    return AABB3{start.min + deltaMin, start.max + deltaMax};
}

[[nodiscard]] SweepResult3 SweepGjk(const Shape3& shapeA, const Transform3& transformA,
                                    const Shape3& shapeB, const Transform3& transformB,
                                    const Vec3& relative) noexcept {
    Real fraction = 0.0F;
    Vec3 lastNormal{};
    Real lastClosing = 0.0F;

    for (int iteration = 0; iteration < kCcd3dMaxAdvanceIterations; ++iteration) {
        const Vec3 query = relative * fraction;
        Vec3 closest{};
        const bool touching =
            GjkClosestPoint(shapeA, transformA, shapeB, transformB, query, closest);
        if (touching) {
            Real hitFraction = fraction;
            if (lastClosing > kCcd3dMinimumClosingDisplacement &&
                lastNormal.LengthSquared() > 0.0F) {
                hitFraction += kCcd3dOverlapTarget / lastClosing;
            }
            hitFraction = std::clamp(hitFraction, 0.0F, 1.0F);
            return SweepResult3{true, hitFraction};
        }

        const Vec3 delta = query - closest;
        const Real distance = delta.Length();
        Vec3 normal{};
        if (distance > kCcd3dNormalEpsilon) {
            normal = delta / distance;
        } else if (lastNormal.LengthSquared() > 0.0F) {
            normal = lastNormal;
        } else {
            return SweepResult3{};
        }

        const Real closing = -Dot(relative, normal);
        if (distance <= kCcd3dHitDistance) {
            if (closing <= kCcd3dMinimumClosingDisplacement) {
                return SweepResult3{};
            }
            Real hitFraction = fraction + (distance + kCcd3dOverlapTarget) / closing;
            if (hitFraction < 0.0F) {
                hitFraction = 0.0F;
            }
            if (hitFraction > 1.0F) {
                hitFraction = 1.0F;
            }
            return SweepResult3{true, hitFraction};
        }
        if (closing <= kCcd3dMinimumClosingDisplacement) {
            return SweepResult3{};
        }

        // Supporting-plane advance: C lies entirely behind the plane through
        // `closest` with normal `normal`, so the ray cannot contact before it
        // crosses that plane. Each iteration is therefore a conservative lower
        // bound that monotonically approaches the true time of impact.
        const Real step = distance / closing;
        const Real nextFraction = fraction + step;
        if (nextFraction > 1.0F + kCcd3dFractionTolerance) {
            return SweepResult3{};
        }
        if (nextFraction <= fraction + kCcd3dFractionTolerance && nextFraction < 1.0F) {
            // Numerical plateau very close to contact: treat the current
            // supporting plane as the impact and advance only by the overlap
            // target.
            if (closing <= kCcd3dMinimumClosingDisplacement) {
                return SweepResult3{};
            }
            Real hitFraction = fraction + (distance + kCcd3dOverlapTarget) / closing;
            hitFraction = std::clamp(hitFraction, 0.0F, 1.0F);
            return SweepResult3{true, hitFraction};
        }
        lastNormal = normal;
        lastClosing = closing;
        fraction = std::min(nextFraction, 1.0F);
    }

    // Iteration cap reached while still separated. Returning the last
    // conservative fraction keeps the motion tunnel-free at the cost of a
    // slightly early stop for pathological near-tangent configurations.
    if (lastClosing > kCcd3dMinimumClosingDisplacement) {
        return SweepResult3{true, std::clamp(fraction, 0.0F, 1.0F)};
    }
    return SweepResult3{};
}

} // namespace

SweepResult3 SweepShapes3D(const Shape3& shapeA, const Transform3& transformA,
                           const Vec3& displacementA, const Shape3& shapeB,
                           const Transform3& transformB, const Vec3& displacementB) noexcept {
    if (!IsFiniteVec3(displacementA) || !IsFiniteVec3(displacementB)) {
        return SweepResult3{};
    }
    const Vec3 relative = displacementA - displacementB;
    if (relative.LengthSquared() <= kCcd3dRelativeEpsilonSquared) {
        return SweepResult3{};
    }

    const AABB3 startA = ComputeWorldAabb(shapeA, transformA);
    const AABB3 startB = ComputeWorldAabb(shapeB, transformB);
    if (!SweptAabb(startA, displacementA).Overlaps(SweptAabb(startB, displacementB))) {
        return SweepResult3{};
    }
    // Pairs already touching at fraction zero are resolved by the normal
    // narrowphase/solver pass. Requiring initial AABB overlap matches the
    // broadphase condition that admits such pairs.
    if (startA.Overlaps(startB) && Collide(shapeA, transformA, shapeB, transformB).IsTouching()) {
        return SweepResult3{};
    }
    return SweepGjk(shapeA, transformA, shapeB, transformB, relative);
}

} // namespace vectors::detail
