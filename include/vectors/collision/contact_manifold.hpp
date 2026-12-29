#pragma once

#include "vectors/math/real.hpp"
#include "vectors/math/vec2.hpp"

#include <array>
#include <cstdint>

namespace vectors {

/// Absolute tolerance for geometric contact comparisons in meters.
inline constexpr Real kContactTolerance = 1.0e-4F;

/// Tolerance used to resolve near-equal SAT axis depths.
inline constexpr Real kContactAxisTieTolerance = 1.0e-6F;

enum class FeatureKind : std::uint8_t {
    None = 0,
    Vertex = 1,
    Edge = 2,
};

/// Packs a feature kind in the high two bits and a stable index in the low 30 bits.
[[nodiscard]] constexpr std::uint32_t PackFeature(FeatureKind kind, std::uint32_t index) noexcept {
    return (static_cast<std::uint32_t>(kind) << 30U) | (index & 0x3FFFFFFFU);
}

[[nodiscard]] constexpr FeatureKind FeatureKindOf(std::uint32_t featureId) noexcept {
    return static_cast<FeatureKind>(featureId >> 30U);
}

[[nodiscard]] constexpr std::uint32_t FeatureIndexOf(std::uint32_t featureId) noexcept {
    return featureId & 0x3FFFFFFFU;
}

/// One contact point in world space. Penetration is non-negative in meters.
struct ContactPoint {
    Vec2 position{};
    Real penetration = 0.0F;
    std::uint32_t featureId = 0U;
};

/// 2D contact manifold. Normal always points from shape A to shape B.
/// Points are in deterministic order and there are at most two points.
struct ContactManifold {
    Vec2 normal{};
    std::array<ContactPoint, 2> points{};
    std::uint8_t pointCount = 0U;

    [[nodiscard]] constexpr bool IsTouching() const noexcept {
        return pointCount > 0U;
    }
};

} // namespace vectors
