#include "vectors/collision/shapes.hpp"

#include "collision/collision_internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace vectors {

namespace {

[[nodiscard]] bool IsFinite(Real value) noexcept {
    return std::isfinite(value);
}

[[nodiscard]] bool IsFiniteVec(const Vec2& value) noexcept {
    return IsFinite(value.x) && IsFinite(value.y);
}

[[nodiscard]] Real SignedArea(const ConvexPolygon& polygon) noexcept {
    Real twiceArea = 0.0F;
    for (std::size_t i = 0U; i < polygon.vertexCount; ++i) {
        const Vec2& current = polygon.vertices[i];
        const Vec2& next = polygon.vertices[(i + 1U) % polygon.vertexCount];
        twiceArea += Cross(current, next);
    }
    return twiceArea * 0.5F;
}

[[nodiscard]] ShapeError ValidatePolygon(const ConvexPolygon& polygon,
                                         bool requireCounterClockwise) noexcept {
    if (polygon.vertexCount < 3U) {
        return ShapeError::TooFewVertices;
    }
    if (polygon.vertexCount > kMaxPolygonVertices) {
        return ShapeError::TooManyVertices;
    }
    for (std::size_t i = 0U; i < polygon.vertexCount; ++i) {
        if (!IsFiniteVec(polygon.vertices[i])) {
            return ShapeError::NonFiniteValue;
        }
    }

    const Real signedArea = SignedArea(polygon);
    if (!IsFinite(signedArea)) {
        return ShapeError::NonFiniteValue;
    }
    if (requireCounterClockwise && signedArea <= kPolygonAreaTolerance) {
        return ShapeError::DegeneratePolygon;
    }
    if (std::fabs(signedArea) <= kPolygonAreaTolerance) {
        return ShapeError::DegeneratePolygon;
    }

    const Real winding = signedArea >= 0.0F ? 1.0F : -1.0F;
    for (std::size_t i = 0U; i < polygon.vertexCount; ++i) {
        const Vec2& a = polygon.vertices[i];
        const Vec2& b = polygon.vertices[(i + 1U) % polygon.vertexCount];
        const Vec2& c = polygon.vertices[(i + 2U) % polygon.vertexCount];
        const Vec2 edge0 = b - a;
        const Vec2 edge1 = c - b;
        const Real turn = Cross(edge0, edge1) * winding;
        if (turn < 0.0F) {
            if (-turn <= kConvexityTolerance) {
                return ShapeError::DegeneratePolygon;
            }
            return ShapeError::NonConvexPolygon;
        }
        if (turn <= kConvexityTolerance) {
            return ShapeError::DegeneratePolygon;
        }
    }
    return ShapeError::None;
}

} // namespace

ShapeResult MakeCircle(Real radius) noexcept {
    ShapeResult result{};
    if (!IsFinite(radius)) {
        result.error = ShapeError::NonFiniteValue;
        return result;
    }
    if (radius <= kShapeLengthTolerance) {
        result.error = ShapeError::InvalidRadius;
        return result;
    }

    result.shape.type = ShapeType::Circle;
    result.shape.circle.radius = radius;
    return result;
}

ShapeResult MakeBox(Real halfWidth, Real halfHeight) noexcept {
    ShapeResult result{};
    if (!IsFinite(halfWidth) || !IsFinite(halfHeight)) {
        result.error = ShapeError::NonFiniteValue;
        return result;
    }
    if (halfWidth <= kShapeLengthTolerance || halfHeight <= kShapeLengthTolerance) {
        result.error = ShapeError::InvalidHalfExtents;
        return result;
    }

    result.shape.type = ShapeType::Box;
    result.shape.box.halfWidth = halfWidth;
    result.shape.box.halfHeight = halfHeight;
    return result;
}

ShapeResult MakePolygon(std::span<const Vec2> vertices) noexcept {
    ShapeResult result{};
    if (vertices.size() < 3U) {
        result.error = ShapeError::TooFewVertices;
        return result;
    }
    if (vertices.size() > kMaxPolygonVertices) {
        result.error = ShapeError::TooManyVertices;
        return result;
    }

    ConvexPolygon polygon{};
    polygon.vertexCount = vertices.size();
    for (std::size_t i = 0U; i < vertices.size(); ++i) {
        if (!IsFiniteVec(vertices[i])) {
            result.error = ShapeError::NonFiniteValue;
            return result;
        }
        polygon.vertices[i] = vertices[i];
    }

    if (SignedArea(polygon) < 0.0F) {
        std::reverse(polygon.vertices.begin(),
                     polygon.vertices.begin() + static_cast<std::ptrdiff_t>(polygon.vertexCount));
    }

    const ShapeError error = ValidatePolygon(polygon, true);
    if (error != ShapeError::None) {
        result.error = error;
        return result;
    }

    result.shape.type = ShapeType::ConvexPolygon;
    result.shape.polygon = polygon;
    return result;
}

bool IsValidShape(const Shape& shape) noexcept {
    switch (shape.type) {
    case ShapeType::Circle:
        return IsFinite(shape.circle.radius) && shape.circle.radius > kShapeLengthTolerance;
    case ShapeType::Box:
        return IsFinite(shape.box.halfWidth) && IsFinite(shape.box.halfHeight) &&
               shape.box.halfWidth > kShapeLengthTolerance &&
               shape.box.halfHeight > kShapeLengthTolerance;
    case ShapeType::ConvexPolygon:
        return ValidatePolygon(shape.polygon, true) == ShapeError::None;
    }
    return false;
}

const char* ShapeErrorName(ShapeError error) noexcept {
    switch (error) {
    case ShapeError::None:
        return "none";
    case ShapeError::NonFiniteValue:
        return "non-finite value";
    case ShapeError::InvalidRadius:
        return "invalid radius";
    case ShapeError::InvalidHalfExtents:
        return "invalid half extents";
    case ShapeError::InvalidDensity:
        return "invalid density";
    case ShapeError::TooFewVertices:
        return "too few vertices";
    case ShapeError::TooManyVertices:
        return "too many vertices";
    case ShapeError::DegeneratePolygon:
        return "degenerate polygon";
    case ShapeError::NonConvexPolygon:
        return "non-convex polygon";
    }
    return "unknown shape error";
}

AABB2 ComputeWorldAabb(const Shape& shape, const Transform2& transform) noexcept {
    if (!IsValidShape(shape)) {
        return AABB2{};
    }
    return detail::ComputeWorldAabbTrusted(shape, transform);
}

namespace detail {

AABB2 ComputeWorldAabbTrusted(const Shape& shape, const Transform2& transform) noexcept {
    switch (shape.type) {
    case ShapeType::Circle: {
        const Vec2 center = transform.Translation();
        const Real radius = shape.circle.radius;
        return AABB2{Vec2{center.x - radius, center.y - radius},
                     Vec2{center.x + radius, center.y + radius}};
    }
    case ShapeType::Box: {
        const Real halfWidth = shape.box.halfWidth;
        const Real halfHeight = shape.box.halfHeight;
        const Vec2 corners[] = {
            Vec2{-halfWidth, -halfHeight},
            Vec2{halfWidth, -halfHeight},
            Vec2{halfWidth, halfHeight},
            Vec2{-halfWidth, halfHeight},
        };
        Vec2 minimum = transform.TransformPoint(corners[0]);
        Vec2 maximum = minimum;
        for (std::size_t i = 1U; i < 4U; ++i) {
            const Vec2 point = transform.TransformPoint(corners[i]);
            minimum.x = std::min(minimum.x, point.x);
            minimum.y = std::min(minimum.y, point.y);
            maximum.x = std::max(maximum.x, point.x);
            maximum.y = std::max(maximum.y, point.y);
        }
        return AABB2{minimum, maximum};
    }
    case ShapeType::ConvexPolygon: {
        const std::size_t count = shape.polygon.vertexCount;
        Vec2 minimum = transform.TransformPoint(shape.polygon.vertices[0]);
        Vec2 maximum = minimum;
        for (std::size_t i = 1U; i < count; ++i) {
            const Vec2 point = transform.TransformPoint(shape.polygon.vertices[i]);
            minimum.x = std::min(minimum.x, point.x);
            minimum.y = std::min(minimum.y, point.y);
            maximum.x = std::max(maximum.x, point.x);
            maximum.y = std::max(maximum.y, point.y);
        }
        return AABB2{minimum, maximum};
    }
    }
    return AABB2{};
}

} // namespace detail

} // namespace vectors
