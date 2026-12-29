#pragma once

#include "vectors/math/real.hpp"
#include "vectors/math/vec3.hpp"

#include <array>
#include <cstdint>

namespace vectors {

/// Maximum number of contact points stored in a 3D manifold.
inline constexpr std::uint8_t kMaxManifoldPoints3 = 4U;

enum class FeatureKind3 : std::uint8_t {
    None = 0,
    Vertex = 1,
    Edge = 2,
    Face = 3,
};

/// Packs a 3D feature kind in the high two bits and a stable index in the low 30 bits.
[[nodiscard]] constexpr std::uint32_t PackFeature3(FeatureKind3 kind,
                                                   std::uint32_t index) noexcept {
    return (static_cast<std::uint32_t>(kind) << 30U) | (index & 0x3FFFFFFFU);
}

[[nodiscard]] constexpr FeatureKind3 FeatureKind3Of(std::uint32_t featureId) noexcept {
    return static_cast<FeatureKind3>(featureId >> 30U);
}

[[nodiscard]] constexpr std::uint32_t FeatureIndex3Of(std::uint32_t featureId) noexcept {
    return featureId & 0x3FFFFFFFU;
}

/// One contact point in world space. Penetration is non-negative in meters.
struct ContactPoint3 {
    Vec3 position{};
    Real penetration = 0.0F;
    std::uint32_t featureId = 0U;
};

/// 3D contact manifold. Normal always points from shape A to shape B.
/// Points are in deterministic order and there are at most four points.
struct ContactManifold3 {
    Vec3 normal{};
    std::array<ContactPoint3, kMaxManifoldPoints3> points{};
    std::uint8_t pointCount = 0U;

    [[nodiscard]] constexpr bool IsTouching() const noexcept {
        return pointCount > 0U;
    }
};

} // namespace vectors
