#pragma once

#include "vectors/math/vec3.hpp"

namespace vectors {

/// Axis-aligned bounding box in 3D, represented by inclusive min/max corners.
///
/// All predicates treat touching boundaries as overlap/containment. Callers
/// must keep min <= max on every axis.
struct AABB3 {
    Vec3 min{};
    Vec3 max{};

    constexpr AABB3() noexcept = default;

    constexpr AABB3(const Vec3& minPoint, const Vec3& maxPoint) noexcept
        : min(minPoint), max(maxPoint) {}

    [[nodiscard]] constexpr bool Contains(const Vec3& point) const noexcept {
        return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y &&
               point.z >= min.z && point.z <= max.z;
    }

    [[nodiscard]] constexpr bool Contains(const AABB3& other) const noexcept {
        return other.min.x >= min.x && other.max.x <= max.x && other.min.y >= min.y &&
               other.max.y <= max.y && other.min.z >= min.z && other.max.z <= max.z;
    }

    [[nodiscard]] constexpr bool Overlaps(const AABB3& other) const noexcept {
        return min.x <= other.max.x && max.x >= other.min.x && min.y <= other.max.y &&
               max.y >= other.min.y && min.z <= other.max.z && max.z >= other.min.z;
    }

    /// Returns the smallest box containing both boxes.
    [[nodiscard]] constexpr AABB3 Merged(const AABB3& other) const noexcept {
        return AABB3{ComponentMin(min, other.min), ComponentMax(max, other.max)};
    }

    /// Returns a box expanded outward by the same margin on every axis.
    [[nodiscard]] constexpr AABB3 Expanded(Real margin) const noexcept {
        const Vec3 offset{margin, margin, margin};
        return AABB3{min - offset, max + offset};
    }

    [[nodiscard]] constexpr Vec3 Center() const noexcept {
        return (min + max) * 0.5F;
    }

    [[nodiscard]] constexpr Vec3 Extents() const noexcept {
        return (max - min) * 0.5F;
    }
};

} // namespace vectors
