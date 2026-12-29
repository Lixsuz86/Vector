#pragma once

#include "vectors/math/vec2.hpp"

namespace vectors {

/// Axis-aligned bounding box in 2D, represented by inclusive min/max corners.
///
/// All predicates treat touching boundaries as overlap/containment. Callers
/// must keep min.x <= max.x and min.y <= max.y.
struct AABB2 {
    Vec2 min{};
    Vec2 max{};

    constexpr AABB2() noexcept = default;

    constexpr AABB2(const Vec2& minPoint, const Vec2& maxPoint) noexcept
        : min(minPoint), max(maxPoint) {}

    /// Returns true when the point lies inside or on the boundary.
    [[nodiscard]] constexpr bool Contains(const Vec2& point) const noexcept {
        return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y;
    }

    /// Returns true when the other box lies fully inside or on the boundary.
    [[nodiscard]] constexpr bool Contains(const AABB2& other) const noexcept {
        return other.min.x >= min.x && other.max.x <= max.x && other.min.y >= min.y &&
               other.max.y <= max.y;
    }

    /// Returns true when the boxes intersect or touch.
    [[nodiscard]] constexpr bool Overlaps(const AABB2& other) const noexcept {
        return min.x <= other.max.x && max.x >= other.min.x && min.y <= other.max.y &&
               max.y >= other.min.y;
    }

    /// Returns the smallest AABB containing both boxes.
    [[nodiscard]] constexpr AABB2 Merged(const AABB2& other) const noexcept {
        return AABB2{
            Vec2{min.x < other.min.x ? min.x : other.min.x,
                 min.y < other.min.y ? min.y : other.min.y},
            Vec2{max.x > other.max.x ? max.x : other.max.x,
                 max.y > other.max.y ? max.y : other.max.y},
        };
    }
};

} // namespace vectors
