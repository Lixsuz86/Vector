#include "ccd.hpp"

#include "vectors/collision/narrowphase.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace vectors::detail {

namespace {

constexpr Real kCcdParallelEpsilon = 1.0e-8F;
constexpr Real kCcdSegmentTolerance = 1.0e-4F;

struct WorldPolygon {
    std::array<Vec2, kMaxPolygonVertices> vertices{};
    std::size_t count = 0U;
};

[[nodiscard]] bool IsFiniteVec(const Vec2& value) noexcept {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

[[nodiscard]] WorldPolygon MakeWorldPolygon(const Shape& shape,
                                            const Transform2& transform) noexcept {
    WorldPolygon polygon{};
    if (shape.type == ShapeType::Box) {
        const Real halfWidth = shape.box.halfWidth;
        const Real halfHeight = shape.box.halfHeight;
        polygon.vertices[0] = transform.TransformPoint(Vec2{-halfWidth, -halfHeight});
        polygon.vertices[1] = transform.TransformPoint(Vec2{halfWidth, -halfHeight});
        polygon.vertices[2] = transform.TransformPoint(Vec2{halfWidth, halfHeight});
        polygon.vertices[3] = transform.TransformPoint(Vec2{-halfWidth, halfHeight});
        polygon.count = 4U;
    } else if (shape.type == ShapeType::ConvexPolygon) {
        polygon.count = shape.polygon.vertexCount;
        for (std::size_t i = 0U; i < polygon.count; ++i) {
            polygon.vertices[i] = transform.TransformPoint(shape.polygon.vertices[i]);
        }
    }
    return polygon;
}

[[nodiscard]] bool IsPolygonShape(const Shape& shape) noexcept {
    return shape.type == ShapeType::Box || shape.type == ShapeType::ConvexPolygon;
}

void ProjectPolygon(const WorldPolygon& polygon, const Vec2& axis, Real& minimum,
                    Real& maximum) noexcept {
    minimum = Dot(polygon.vertices[0], axis);
    maximum = minimum;
    for (std::size_t i = 1U; i < polygon.count; ++i) {
        const Real projection = Dot(polygon.vertices[i], axis);
        minimum = std::min(minimum, projection);
        maximum = std::max(maximum, projection);
    }
}

struct SweepInterval {
    Real enter = 0.0F;
    Real exit = 1.0F;
};

/// Clips the sweep interval against one projection axis. Returns false when the
/// shapes can never overlap on that axis within the step.
[[nodiscard]] bool ClipAxis(const WorldPolygon& polygonA, const WorldPolygon& polygonB,
                            const Vec2& relative, const Vec2& axis,
                            SweepInterval& interval) noexcept {
    const Real lengthSquared = axis.LengthSquared();
    if (lengthSquared <= 0.0F) {
        return true;
    }
    const Vec2 unitAxis = axis / std::sqrt(lengthSquared);
    Real minA = 0.0F;
    Real maxA = 0.0F;
    Real minB = 0.0F;
    Real maxB = 0.0F;
    ProjectPolygon(polygonA, unitAxis, minA, maxA);
    ProjectPolygon(polygonB, unitAxis, minB, maxB);

    const Real centerA = (minA + maxA) * 0.5F;
    const Real centerB = (minB + maxB) * 0.5F;
    const Real radius =
        std::max(0.0F, (maxA - minA) * 0.5F + (maxB - minB) * 0.5F - kCcdOverlapTarget);
    const Real offset = centerA - centerB;
    const Real velocity = Dot(relative, unitAxis);

    if (std::fabs(velocity) <= kCcdParallelEpsilon) {
        return std::fabs(offset) <= radius;
    }

    const Real t1 = (-radius - offset) / velocity;
    const Real t2 = (radius - offset) / velocity;
    const Real lower = std::min(t1, t2);
    const Real upper = std::max(t1, t2);
    interval.enter = std::max(interval.enter, lower);
    interval.exit = std::min(interval.exit, upper);
    return interval.enter <= interval.exit;
}

[[nodiscard]] SweepResult SweepPolygons(const WorldPolygon& polygonA, const WorldPolygon& polygonB,
                                        const Vec2& relative) noexcept {
    SweepInterval interval{};
    for (std::size_t i = 0U; i < polygonA.count; ++i) {
        const Vec2& a = polygonA.vertices[i];
        const Vec2& b = polygonA.vertices[(i + 1U) % polygonA.count];
        const Vec2 edge = b - a;
        const Vec2 outward{edge.y, -edge.x};
        if (!ClipAxis(polygonA, polygonB, relative, outward, interval)) {
            return SweepResult{};
        }
    }
    for (std::size_t i = 0U; i < polygonB.count; ++i) {
        const Vec2& a = polygonB.vertices[i];
        const Vec2& b = polygonB.vertices[(i + 1U) % polygonB.count];
        const Vec2 edge = b - a;
        const Vec2 outward{edge.y, -edge.x};
        if (!ClipAxis(polygonA, polygonB, relative, outward, interval)) {
            return SweepResult{};
        }
    }
    if (interval.enter > 1.0F) {
        return SweepResult{};
    }
    SweepResult result{};
    result.hit = true;
    result.fraction = std::clamp(interval.enter, 0.0F, 1.0F);
    return result;
}

[[nodiscard]] bool SweepCircleCircle(const Vec2& centerA, Real radiusA, const Vec2& centerB,
                                     Real radiusB, const Vec2& relative,
                                     SweepResult& result) noexcept {
    const Real radiusSum = std::max(0.0F, radiusA + radiusB - kCcdOverlapTarget);
    const Vec2 offset = centerA - centerB;
    const Real c = offset.LengthSquared() - radiusSum * radiusSum;
    if (c <= 0.0F) {
        result.hit = true;
        result.fraction = 0.0F;
        return true;
    }
    const Real a = relative.LengthSquared();
    if (a <= 0.0F) {
        return false;
    }
    const Real b = Dot(offset, relative);
    const Real discriminant = b * b - a * c;
    if (discriminant < 0.0F) {
        return false;
    }
    const Real root = std::sqrt(discriminant);
    const Real tEnter = (-b - root) / a;
    const Real tExit = (-b + root) / a;
    if (tExit < 0.0F || tEnter > 1.0F) {
        return false;
    }
    result.hit = true;
    result.fraction = std::clamp(tEnter, 0.0F, 1.0F);
    return true;
}

void ConsiderFraction(SweepResult& best, Real fraction) noexcept {
    if (fraction < 0.0F || fraction > 1.0F) {
        return;
    }
    if (!best.hit || fraction < best.fraction) {
        best.hit = true;
        best.fraction = fraction;
    }
}

/// Ray cast from `origin` along `direction` against a static circle.
void ConsiderRayCircle(const Vec2& origin, const Vec2& direction, const Vec2& center, Real radius,
                       SweepResult& best) noexcept {
    const Vec2 offset = origin - center;
    const Real a = direction.LengthSquared();
    if (a <= 0.0F) {
        return;
    }
    const Real c = offset.LengthSquared() - radius * radius;
    if (c <= 0.0F) {
        ConsiderFraction(best, 0.0F);
        return;
    }
    const Real b = Dot(offset, direction);
    const Real discriminant = b * b - a * c;
    if (discriminant < 0.0F) {
        return;
    }
    const Real root = std::sqrt(discriminant);
    const Real tEnter = (-b - root) / a;
    const Real tExit = (-b + root) / a;
    if (tExit < 0.0F) {
        return;
    }
    ConsiderFraction(best, tEnter);
}

[[nodiscard]] SweepResult SweepCirclePolygon(const Vec2& center, Real radius,
                                             const WorldPolygon& polygon,
                                             const Vec2& displacement) noexcept {
    SweepResult best{};
    const Real expandedRadius = std::max(0.0F, radius - kCcdOverlapTarget);

    for (std::size_t i = 0U; i < polygon.count; ++i) {
        const Vec2& a = polygon.vertices[i];
        const Vec2& b = polygon.vertices[(i + 1U) % polygon.count];
        const Vec2 edge = b - a;
        const Real edgeLength = edge.Length();
        if (edgeLength <= 0.0F) {
            continue;
        }
        const Vec2 outward{edge.y / edgeLength, -edge.x / edgeLength};
        const Vec2 start = a + outward * expandedRadius;
        const Vec2 end = b + outward * expandedRadius;
        const Vec2 segment = end - start;
        const Real denominator = Cross(displacement, segment);
        if (std::fabs(denominator) <= kCcdParallelEpsilon) {
            continue;
        }
        const Vec2 offset = start - center;
        const Real t = Cross(offset, segment) / denominator;
        const Real s = Cross(offset, displacement) / denominator;
        if (s < -kCcdSegmentTolerance || s > 1.0F + kCcdSegmentTolerance) {
            continue;
        }
        ConsiderFraction(best, t);
    }
    for (std::size_t i = 0U; i < polygon.count; ++i) {
        ConsiderRayCircle(center, displacement, polygon.vertices[i], expandedRadius, best);
    }
    return best;
}

} // namespace

SweepResult SweepShapes(const Shape& shapeA, const Transform2& transformA,
                        const Vec2& displacementA, const Shape& shapeB,
                        const Transform2& transformB, const Vec2& displacementB) noexcept {
    if (!IsFiniteVec(displacementA) || !IsFiniteVec(displacementB)) {
        return SweepResult{};
    }
    // Pairs whose AABBs already overlap and that narrowphase reports as touching
    // are handled by the normal narrowphase/solver pass before integration.
    // A narrowphase-only tolerance hit whose AABBs do not overlap has no
    // broadphase pair, so it still needs a swept clamp.
    if (ComputeWorldAabb(shapeA, transformA).Overlaps(ComputeWorldAabb(shapeB, transformB)) &&
        Collide(shapeA, transformA, shapeB, transformB).IsTouching()) {
        return SweepResult{};
    }

    const Vec2 relative = displacementA - displacementB;
    if (relative.LengthSquared() <= kCcdParallelEpsilon * kCcdParallelEpsilon) {
        return SweepResult{};
    }

    if (shapeA.type == ShapeType::Circle && shapeB.type == ShapeType::Circle) {
        SweepResult result{};
        if (SweepCircleCircle(transformA.Translation(), shapeA.circle.radius,
                              transformB.Translation(), shapeB.circle.radius, relative, result)) {
            return result;
        }
        return SweepResult{};
    }

    if (shapeA.type == ShapeType::Circle && IsPolygonShape(shapeB)) {
        const WorldPolygon polygon = MakeWorldPolygon(shapeB, transformB);
        return SweepCirclePolygon(transformA.Translation(), shapeA.circle.radius, polygon,
                                  relative);
    }
    if (IsPolygonShape(shapeA) && shapeB.type == ShapeType::Circle) {
        const WorldPolygon polygon = MakeWorldPolygon(shapeA, transformA);
        // The circle is B; its motion relative to the fixed polygon A is -relative.
        return SweepCirclePolygon(transformB.Translation(), shapeB.circle.radius, polygon,
                                  -relative);
    }
    if (IsPolygonShape(shapeA) && IsPolygonShape(shapeB)) {
        const WorldPolygon polygonA = MakeWorldPolygon(shapeA, transformA);
        const WorldPolygon polygonB = MakeWorldPolygon(shapeB, transformB);
        return SweepPolygons(polygonA, polygonB, relative);
    }
    return SweepResult{};
}

} // namespace vectors::detail
