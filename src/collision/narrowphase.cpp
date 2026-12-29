#include "vectors/collision/narrowphase.hpp"

#include "collision/collision_internal.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <limits>

namespace vectors {

namespace {

/// Non-owning view of a world-space convex polygon and its precomputed outward
/// edge normals. Normals are computed once and reused by SAT and clipping.
struct PolygonView {
    const Vec2* vertices = nullptr;
    const Vec2* normals = nullptr;
    std::size_t count = 0U;
};

struct PolygonStorage {
    std::array<Vec2, kMaxPolygonVertices> vertices{};
    std::array<Vec2, kMaxPolygonVertices> normals{};
    std::size_t count = 0U;

    [[nodiscard]] PolygonView View() const noexcept {
        return PolygonView{vertices.data(), normals.data(), count};
    }
};

struct BoxPolygon {
    std::array<Vec2, 4> vertices{};
    std::array<Vec2, 4> normals{};

    [[nodiscard]] PolygonView View() const noexcept {
        return PolygonView{vertices.data(), normals.data(), 4U};
    }
};

[[nodiscard]] bool IsFiniteVec(const Vec2& value) noexcept {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

[[nodiscard]] bool IsFiniteTransform(const Transform2& transform) noexcept {
    return IsFiniteVec(transform.Translation()) && std::isfinite(transform.Rotation().Cos()) &&
           std::isfinite(transform.Rotation().Sin());
}

[[nodiscard]] Vec2 EdgeOutwardNormal(const Vec2& a, const Vec2& b) noexcept {
    const Vec2 edge = b - a;
    return Vec2{edge.y, -edge.x}.NormalizedOrZero();
}

void FillEdgeNormals(Vec2* normals, const Vec2* vertices, std::size_t count) noexcept {
    for (std::size_t i = 0U; i < count; ++i) {
        normals[i] = EdgeOutwardNormal(vertices[i], vertices[(i + 1U) % count]);
    }
}

void MakeBoxWorldPolygon(const Shape& shape, const Transform2& transform,
                         BoxPolygon& polygon) noexcept {
    const Real halfWidth = shape.box.halfWidth;
    const Real halfHeight = shape.box.halfHeight;
    polygon.vertices[0] = transform.TransformPoint(Vec2{-halfWidth, -halfHeight});
    polygon.vertices[1] = transform.TransformPoint(Vec2{halfWidth, -halfHeight});
    polygon.vertices[2] = transform.TransformPoint(Vec2{halfWidth, halfHeight});
    polygon.vertices[3] = transform.TransformPoint(Vec2{-halfWidth, halfHeight});
    FillEdgeNormals(polygon.normals.data(), polygon.vertices.data(), 4U);
}

void MakePolygonStorage(const Shape& shape, const Transform2& transform,
                        PolygonStorage& polygon) noexcept {
    polygon.count = shape.polygon.vertexCount;
    for (std::size_t i = 0U; i < polygon.count; ++i) {
        polygon.vertices[i] = transform.TransformPoint(shape.polygon.vertices[i]);
    }
    FillEdgeNormals(polygon.normals.data(), polygon.vertices.data(), polygon.count);
}

void MakePolygonVertices(const Shape& shape, const Transform2& transform,
                         PolygonStorage& polygon) noexcept {
    polygon.count = shape.type == ShapeType::Box ? 4U : shape.polygon.vertexCount;
    if (shape.type == ShapeType::Box) {
        const Real halfWidth = shape.box.halfWidth;
        const Real halfHeight = shape.box.halfHeight;
        polygon.vertices[0] = transform.TransformPoint(Vec2{-halfWidth, -halfHeight});
        polygon.vertices[1] = transform.TransformPoint(Vec2{halfWidth, -halfHeight});
        polygon.vertices[2] = transform.TransformPoint(Vec2{halfWidth, halfHeight});
        polygon.vertices[3] = transform.TransformPoint(Vec2{-halfWidth, halfHeight});
        return;
    }
    for (std::size_t i = 0U; i < polygon.count; ++i) {
        polygon.vertices[i] = transform.TransformPoint(shape.polygon.vertices[i]);
    }
}

[[nodiscard]] std::uint32_t RealKey(Real value) noexcept {
    return std::bit_cast<std::uint32_t>(value);
}

[[nodiscard]] int CompareRealBits(Real lhs, Real rhs) noexcept {
    const std::uint32_t a = RealKey(lhs);
    const std::uint32_t b = RealKey(rhs);
    if (a < b) {
        return -1;
    }
    if (a > b) {
        return 1;
    }
    return 0;
}

[[nodiscard]] int CompareShapeKeys(const Shape& shapeA, const Transform2& transformA,
                                   const Shape& shapeB, const Transform2& transformB) noexcept {
    const auto typeA = static_cast<std::uint8_t>(shapeA.type);
    const auto typeB = static_cast<std::uint8_t>(shapeB.type);
    if (typeA != typeB) {
        return typeA < typeB ? -1 : 1;
    }

    switch (shapeA.type) {
    case ShapeType::Circle: {
        const int comparison = CompareRealBits(shapeA.circle.radius, shapeB.circle.radius);
        if (comparison != 0) {
            return comparison;
        }
        break;
    }
    case ShapeType::Box: {
        int comparison = CompareRealBits(shapeA.box.halfWidth, shapeB.box.halfWidth);
        if (comparison != 0) {
            return comparison;
        }
        comparison = CompareRealBits(shapeA.box.halfHeight, shapeB.box.halfHeight);
        if (comparison != 0) {
            return comparison;
        }
        break;
    }
    case ShapeType::ConvexPolygon: {
        if (shapeA.polygon.vertexCount != shapeB.polygon.vertexCount) {
            return shapeA.polygon.vertexCount < shapeB.polygon.vertexCount ? -1 : 1;
        }
        for (std::size_t i = 0U; i < shapeA.polygon.vertexCount; ++i) {
            int comparison =
                CompareRealBits(shapeA.polygon.vertices[i].x, shapeB.polygon.vertices[i].x);
            if (comparison != 0) {
                return comparison;
            }
            comparison =
                CompareRealBits(shapeA.polygon.vertices[i].y, shapeB.polygon.vertices[i].y);
            if (comparison != 0) {
                return comparison;
            }
        }
        break;
    }
    }

    int comparison = CompareRealBits(transformA.Translation().x, transformB.Translation().x);
    if (comparison != 0) {
        return comparison;
    }
    comparison = CompareRealBits(transformA.Translation().y, transformB.Translation().y);
    if (comparison != 0) {
        return comparison;
    }
    comparison = CompareRealBits(transformA.Rotation().Cos(), transformB.Rotation().Cos());
    if (comparison != 0) {
        return comparison;
    }
    return CompareRealBits(transformA.Rotation().Sin(), transformB.Rotation().Sin());
}

[[nodiscard]] ContactManifold CollideCircleCircle(const Circle& circleA,
                                                  const Transform2& transformA,
                                                  const Circle& circleB,
                                                  const Transform2& transformB) noexcept {
    const Vec2 centerA = transformA.Translation();
    const Vec2 centerB = transformB.Translation();
    const Vec2 delta = centerB - centerA;
    const Real distanceSquared = delta.LengthSquared();
    const Real radiusSum = circleA.radius + circleB.radius;
    const Real toleranceRadiusSum = radiusSum + kContactTolerance;
    if (distanceSquared > toleranceRadiusSum * toleranceRadiusSum) {
        return ContactManifold{};
    }

    const Real distance = std::sqrt(distanceSquared);
    Vec2 normal{1.0F, 0.0F};
    if (distance > 0.0F) {
        normal = delta / distance;
    }
    const Real penetration = std::max(0.0F, radiusSum - distance);
    const Vec2 surfaceA = centerA + normal * circleA.radius;
    const Vec2 surfaceB = centerB - normal * circleB.radius;

    ContactManifold manifold{};
    manifold.normal = normal;
    manifold.pointCount = 1U;
    manifold.points[0].position = (surfaceA + surfaceB) * 0.5F;
    manifold.points[0].penetration = penetration;
    manifold.points[0].featureId = PackFeature(FeatureKind::None, 0U);
    return manifold;
}

[[nodiscard]] ContactManifold CollideCirclePolygon(const Circle& circle,
                                                   const Transform2& circleTransform,
                                                   const Vec2* vertices,
                                                   std::size_t count) noexcept {
    const Vec2 center = circleTransform.Translation();
    const Real radius = circle.radius;

    bool centerInside = true;
    for (std::size_t i = 0U; i < count; ++i) {
        const Vec2& a = vertices[i];
        const Vec2& b = vertices[(i + 1U) % count];
        if (Cross(b - a, center - a) < 0.0F) {
            centerInside = false;
            break;
        }
    }

    ContactManifold manifold{};
    if (centerInside) {
        Real bestDistance = std::numeric_limits<Real>::max();
        Vec2 bestInward{1.0F, 0.0F};
        std::size_t bestEdge = 0U;
        bool foundEdge = false;
        for (std::size_t i = 0U; i < count; ++i) {
            const Vec2& a = vertices[i];
            const Vec2& b = vertices[(i + 1U) % count];
            const Vec2 edge = b - a;
            const Real edgeLength = edge.Length();
            if (edgeLength <= 0.0F) {
                continue;
            }
            const Vec2 inward{-edge.y / edgeLength, edge.x / edgeLength};
            const Real distance = Dot(center - a, inward);
            if (!foundEdge || distance < bestDistance) {
                foundEdge = true;
                bestDistance = distance;
                bestInward = inward;
                bestEdge = i;
            }
        }
        if (!foundEdge) {
            return manifold;
        }
        if (bestDistance < 0.0F) {
            bestDistance = 0.0F;
        }

        const Real penetration = radius + bestDistance;
        manifold.normal = bestInward;
        manifold.pointCount = 1U;
        manifold.points[0].position = center - bestInward * ((bestDistance + radius) * 0.5F);
        manifold.points[0].penetration = penetration;
        manifold.points[0].featureId =
            PackFeature(FeatureKind::Edge, static_cast<std::uint32_t>(bestEdge));
        return manifold;
    }

    Real bestDistanceSquared = std::numeric_limits<Real>::max();
    Vec2 bestPoint{};
    std::size_t bestEdge = 0U;
    Real bestT = 0.0F;
    bool foundClosest = false;
    for (std::size_t i = 0U; i < count; ++i) {
        const Vec2& a = vertices[i];
        const Vec2& b = vertices[(i + 1U) % count];
        const Vec2 edge = b - a;
        const Real edgeLengthSquared = edge.LengthSquared();
        if (edgeLengthSquared <= 0.0F) {
            continue;
        }
        Real t = Dot(center - a, edge) / edgeLengthSquared;
        t = std::clamp(t, 0.0F, 1.0F);
        const Vec2 closest = a + edge * t;
        const Real distanceSquared = (center - closest).LengthSquared();
        if (!foundClosest || distanceSquared < bestDistanceSquared) {
            foundClosest = true;
            bestDistanceSquared = distanceSquared;
            bestPoint = closest;
            bestEdge = i;
            bestT = t;
        }
    }
    if (!foundClosest) {
        return manifold;
    }

    const Real distance = std::sqrt(bestDistanceSquared);
    if (distance > radius + kContactTolerance) {
        return manifold;
    }

    Vec2 normal{1.0F, 0.0F};
    if (distance > 0.0F) {
        normal = (bestPoint - center) / distance;
    }
    const Real penetration = std::max(0.0F, radius - distance);
    const Vec2 circleSurface = center + normal * radius;

    manifold.normal = normal;
    manifold.pointCount = 1U;
    manifold.points[0].position = (circleSurface + bestPoint) * 0.5F;
    manifold.points[0].penetration = penetration;
    if (bestT <= 0.0F) {
        manifold.points[0].featureId =
            PackFeature(FeatureKind::Vertex, static_cast<std::uint32_t>(bestEdge));
    } else if (bestT >= 1.0F) {
        manifold.points[0].featureId =
            PackFeature(FeatureKind::Vertex, static_cast<std::uint32_t>((bestEdge + 1U) % count));
    } else {
        manifold.points[0].featureId =
            PackFeature(FeatureKind::Edge, static_cast<std::uint32_t>(bestEdge));
    }
    return manifold;
}

void ProjectPolygon(const PolygonView& polygon, const Vec2& axis, Real& minimum,
                    Real& maximum) noexcept {
    minimum = Dot(polygon.vertices[0], axis);
    maximum = minimum;
    for (std::size_t i = 1U; i < polygon.count; ++i) {
        const Real projection = Dot(polygon.vertices[i], axis);
        minimum = std::min(minimum, projection);
        maximum = std::max(maximum, projection);
    }
}

[[nodiscard]] std::uint32_t MakeEdgePairFeature(bool referenceIsB, std::size_t referenceEdge,
                                                std::size_t incidentEdge,
                                                std::size_t ordinal) noexcept {
    const std::uint32_t index = (static_cast<std::uint32_t>(ordinal) & 3U) |
                                ((static_cast<std::uint32_t>(incidentEdge) & 31U) << 2U) |
                                ((static_cast<std::uint32_t>(referenceEdge) & 31U) << 7U) |
                                ((referenceIsB ? 1U : 0U) << 12U);
    return PackFeature(FeatureKind::Edge, index);
}

[[nodiscard]] ContactManifold CollidePolygonPolygon(const PolygonView& polygonA,
                                                    const PolygonView& polygonB) noexcept {
    Real bestPenetration = std::numeric_limits<Real>::max();
    Vec2 bestNormal{1.0F, 0.0F};
    bool bestSourceIsB = false;
    bool found = false;

    const auto testAxis = [&](const Vec2& axis, bool sourceIsB) noexcept {
        if (axis.LengthSquared() <= 0.0F) {
            return true;
        }
        Real minA = 0.0F;
        Real maxA = 0.0F;
        Real minB = 0.0F;
        Real maxB = 0.0F;
        ProjectPolygon(polygonA, axis, minA, maxA);
        ProjectPolygon(polygonB, axis, minB, maxB);
        const Real pushPositive = maxA - minB;
        const Real pushNegative = maxB - minA;
        const Real penetration = std::min(pushPositive, pushNegative);
        if (penetration < -kContactTolerance) {
            return false;
        }
        if (!found || penetration < bestPenetration - kContactAxisTieTolerance) {
            found = true;
            bestPenetration = penetration;
            bestSourceIsB = sourceIsB;
            bestNormal = pushPositive <= pushNegative ? axis : -axis;
        }
        return true;
    };

    for (std::size_t i = 0U; i < polygonA.count; ++i) {
        if (!testAxis(polygonA.normals[i], false)) {
            return ContactManifold{};
        }
    }
    for (std::size_t i = 0U; i < polygonB.count; ++i) {
        if (!testAxis(polygonB.normals[i], true)) {
            return ContactManifold{};
        }
    }
    if (!found) {
        return ContactManifold{};
    }
    bestNormal = bestNormal.NormalizedOrZero();
    if (bestNormal.LengthSquared() <= 0.0F) {
        return ContactManifold{};
    }

    const PolygonView& reference = bestSourceIsB ? polygonB : polygonA;
    const PolygonView& incident = bestSourceIsB ? polygonA : polygonB;
    const Vec2 referenceNormal = bestSourceIsB ? -bestNormal : bestNormal;

    std::size_t referenceEdge = 0U;
    Real bestReferenceAlignment = -std::numeric_limits<Real>::max();
    for (std::size_t i = 0U; i < reference.count; ++i) {
        const Real alignment = Dot(reference.normals[i], referenceNormal);
        if (alignment > bestReferenceAlignment) {
            bestReferenceAlignment = alignment;
            referenceEdge = i;
        }
    }

    std::size_t incidentEdge = 0U;
    Real bestIncidentAlignment = std::numeric_limits<Real>::max();
    for (std::size_t i = 0U; i < incident.count; ++i) {
        const Real alignment = Dot(incident.normals[i], referenceNormal);
        if (alignment < bestIncidentAlignment) {
            bestIncidentAlignment = alignment;
            incidentEdge = i;
        }
    }

    const Vec2 referenceStart = reference.vertices[referenceEdge];
    const Vec2 referenceEnd = reference.vertices[(referenceEdge + 1U) % reference.count];
    const Vec2 referenceVector = referenceEnd - referenceStart;
    const Real referenceLength = referenceVector.Length();
    if (referenceLength <= 0.0F) {
        return ContactManifold{};
    }
    const Vec2 tangent = referenceVector / referenceLength;

    const Vec2 incidentStart = incident.vertices[incidentEdge];
    const Vec2 incidentEnd = incident.vertices[(incidentEdge + 1U) % incident.count];
    const Real startS = Dot(incidentStart - referenceStart, tangent);
    const Real endS = Dot(incidentEnd - referenceStart, tangent);
    const Real deltaS = endS - startS;

    constexpr Real kClipEpsilon = 1.0e-6F;
    Real lowT = 0.0F;
    Real highT = 1.0F;
    if (std::fabs(deltaS) <= kClipEpsilon) {
        if (startS < -kClipEpsilon || startS > referenceLength + kClipEpsilon) {
            return ContactManifold{};
        }
    } else {
        const Real t0 = (0.0F - startS) / deltaS;
        const Real t1 = (referenceLength - startS) / deltaS;
        const Real lower = std::min(t0, t1);
        const Real upper = std::max(t0, t1);
        lowT = std::max(0.0F, lower);
        highT = std::min(1.0F, upper);
        if (lowT > highT + kClipEpsilon) {
            return ContactManifold{};
        }
        lowT = std::clamp(lowT, 0.0F, 1.0F);
        highT = std::clamp(highT, 0.0F, 1.0F);
    }

    const Vec2 incidentVector = incidentEnd - incidentStart;
    const Vec2 clippedLow = incidentStart + incidentVector * lowT;
    const Vec2 clippedHigh = incidentStart + incidentVector * highT;

    ContactManifold manifold{};
    manifold.normal = bestNormal;
    const auto addClippedPoint = [&](const Vec2& point) noexcept {
        if (manifold.pointCount >= 2U) {
            return;
        }
        const Real separation = Dot(point - referenceStart, referenceNormal);
        if (separation > kContactTolerance) {
            return;
        }
        const Real penetration = std::max(0.0F, -separation);
        const std::size_t ordinal = manifold.pointCount;
        manifold.points[ordinal].position = point - referenceNormal * (separation * 0.5F);
        manifold.points[ordinal].penetration = penetration;
        manifold.points[ordinal].featureId =
            MakeEdgePairFeature(bestSourceIsB, referenceEdge, incidentEdge, ordinal);
        ++manifold.pointCount;
    };

    addClippedPoint(clippedLow);
    if ((clippedHigh - clippedLow).LengthSquared() > kClipEpsilon * kClipEpsilon) {
        addClippedPoint(clippedHigh);
    }

    if (manifold.pointCount == 0U) {
        Real bestSeparation = std::numeric_limits<Real>::max();
        Vec2 bestVertex{};
        for (std::size_t i = 0U; i < incident.count; ++i) {
            const Vec2& vertex = incident.vertices[i];
            const Real separation = Dot(vertex - referenceStart, referenceNormal);
            if (separation < bestSeparation) {
                bestSeparation = separation;
                bestVertex = vertex;
            }
        }
        if (bestSeparation <= kContactTolerance) {
            manifold.pointCount = 1U;
            manifold.points[0].position = bestVertex - referenceNormal * (bestSeparation * 0.5F);
            manifold.points[0].penetration = std::max(0.0F, -bestSeparation);
            manifold.points[0].featureId =
                MakeEdgePairFeature(bestSourceIsB, referenceEdge, incidentEdge, 0U);
        }
    }

    if (manifold.pointCount == 0U) {
        return ContactManifold{};
    }
    return manifold;
}

/// Canonical-contact entry point for shapes that were already validated. Only
/// transforms are checked for finiteness so the world hot path avoids a shape
/// validation pass per narrowphase pair.
[[nodiscard]] ContactManifold CollideValidated(const Shape& shapeA, const Transform2& transformA,
                                               const Shape& shapeB,
                                               const Transform2& transformB) noexcept {
    if (!IsFiniteTransform(transformA) || !IsFiniteTransform(transformB)) {
        return ContactManifold{};
    }

    const bool flipped = CompareShapeKeys(shapeA, transformA, shapeB, transformB) > 0;
    const Shape& first = flipped ? shapeB : shapeA;
    const Shape& second = flipped ? shapeA : shapeB;
    const Transform2& firstTransform = flipped ? transformB : transformA;
    const Transform2& secondTransform = flipped ? transformA : transformB;

    ContactManifold manifold{};
    if (first.type == ShapeType::Circle && second.type == ShapeType::Circle) {
        manifold =
            CollideCircleCircle(first.circle, firstTransform, second.circle, secondTransform);
    } else if (first.type == ShapeType::Circle &&
               (second.type == ShapeType::Box || second.type == ShapeType::ConvexPolygon)) {
        PolygonStorage polygon{};
        MakePolygonVertices(second, secondTransform, polygon);
        manifold = CollideCirclePolygon(first.circle, firstTransform, polygon.vertices.data(),
                                        polygon.count);
    } else if ((first.type == ShapeType::Box || first.type == ShapeType::ConvexPolygon) &&
               (second.type == ShapeType::Box || second.type == ShapeType::ConvexPolygon)) {
        BoxPolygon boxA{};
        BoxPolygon boxB{};
        PolygonStorage storageA{};
        PolygonStorage storageB{};
        PolygonView viewA{};
        PolygonView viewB{};
        if (first.type == ShapeType::Box) {
            MakeBoxWorldPolygon(first, firstTransform, boxA);
            viewA = boxA.View();
        } else {
            MakePolygonStorage(first, firstTransform, storageA);
            viewA = storageA.View();
        }
        if (second.type == ShapeType::Box) {
            MakeBoxWorldPolygon(second, secondTransform, boxB);
            viewB = boxB.View();
        } else {
            MakePolygonStorage(second, secondTransform, storageB);
            viewB = storageB.View();
        }
        manifold = CollidePolygonPolygon(viewA, viewB);
    }
    // Type ordering puts Circle before Box/ConvexPolygon, so the only remaining
    // combinations are already covered; anything else is an empty manifold.
    if (flipped && manifold.IsTouching()) {
        manifold.normal = -manifold.normal;
    }
    return manifold;
}

} // namespace

namespace detail {

ContactManifold CollideTrusted(const Shape& shapeA, const Transform2& transformA,
                               const Shape& shapeB, const Transform2& transformB) noexcept {
    return CollideValidated(shapeA, transformA, shapeB, transformB);
}

} // namespace detail

ContactManifold Collide(const Shape& shapeA, const Transform2& transformA, const Shape& shapeB,
                        const Transform2& transformB) noexcept {
    if (!IsValidShape(shapeA) || !IsValidShape(shapeB)) {
        return ContactManifold{};
    }
    return CollideValidated(shapeA, transformA, shapeB, transformB);
}

} // namespace vectors
