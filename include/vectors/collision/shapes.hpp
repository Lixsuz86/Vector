#pragma once

#include "vectors/math/aabb2.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace vectors {

/// Maximum number of vertices stored inline by a convex polygon.
/// Keeping the storage inline avoids heap allocation and keeps shapes value types.
inline constexpr std::size_t kMaxPolygonVertices = 32U;

/// Smallest accepted shape dimension (radius or half extent) in meters.
inline constexpr Real kShapeLengthTolerance = 1.0e-5F;

/// Smallest accepted polygon area in square meters.
inline constexpr Real kPolygonAreaTolerance = 1.0e-8F;

/// Minimum cross product accepted between consecutive polygon edges.
inline constexpr Real kConvexityTolerance = 1.0e-7F;

enum class ShapeType : std::uint8_t {
    Circle,
    Box,
    ConvexPolygon,
};

enum class ShapeError : std::uint8_t {
    None,
    NonFiniteValue,
    InvalidRadius,
    InvalidHalfExtents,
    InvalidDensity,
    TooFewVertices,
    TooManyVertices,
    DegeneratePolygon,
    NonConvexPolygon,
};

struct Circle {
    Real radius = 0.0F;
};

/// Oriented box centered at its local origin.
struct Box {
    Real halfWidth = 0.0F;
    Real halfHeight = 0.0F;
};

/// Convex polygon in counter-clockwise order.
struct ConvexPolygon {
    std::array<Vec2, kMaxPolygonVertices> vertices{};
    std::size_t vertexCount = 0U;
};

/// Value-type shape container. Construct through MakeCircle/MakeBox/MakePolygon
/// so invalid geometry is rejected with an explicit error.
struct Shape {
    ShapeType type = ShapeType::Circle;
    Circle circle{};
    Box box{};
    ConvexPolygon polygon{};
};

struct ShapeResult {
    Shape shape{};
    ShapeError error = ShapeError::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == ShapeError::None;
    }
};

[[nodiscard]] ShapeResult MakeCircle(Real radius) noexcept;
[[nodiscard]] ShapeResult MakeBox(Real halfWidth, Real halfHeight) noexcept;

/// Validates and stores a convex polygon. Clockwise input is reversed into
/// counter-clockwise order; degenerate or non-convex input is rejected.
[[nodiscard]] ShapeResult MakePolygon(std::span<const Vec2> vertices) noexcept;

[[nodiscard]] bool IsValidShape(const Shape& shape) noexcept;

[[nodiscard]] const char* ShapeErrorName(ShapeError error) noexcept;

/// Returns the tight world-space AABB of a valid shape under a rigid transform.
[[nodiscard]] AABB2 ComputeWorldAabb(const Shape& shape, const Transform2& transform) noexcept;

} // namespace vectors
