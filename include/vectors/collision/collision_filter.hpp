#pragma once

#include <cstdint>

namespace vectors {

/// Category, mask and group pair filtering for body collisions.
///
/// Defaults put every body in category bit 0 and accept all categories so a
/// default pair always collides. Rules:
/// - Two bodies sharing the same non-zero group index collide iff the group is
///   positive; a negative group never collides, regardless of category/mask.
/// - Otherwise both bodies must accept the other's category:
///   (a.maskBits & b.categoryBits) != 0 && (b.maskBits & a.categoryBits) != 0.
struct CollisionFilter {
    std::uint32_t categoryBits = 0x00000001U;
    std::uint32_t maskBits = 0xFFFFFFFFU;
    /// Positive groups always collide with themselves, negative groups never do.
    std::int32_t groupIndex = 0;
};

/// Returns true when the two filters allow contact processing.
[[nodiscard]] constexpr bool ShouldCollide(const CollisionFilter& a,
                                           const CollisionFilter& b) noexcept {
    if (a.groupIndex != 0 && a.groupIndex == b.groupIndex) {
        return a.groupIndex > 0;
    }
    return (a.maskBits & b.categoryBits) != 0U && (b.maskBits & a.categoryBits) != 0U;
}

} // namespace vectors
