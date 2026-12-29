#include <catch2/catch_test_macros.hpp>

#include <vectors/collision/collision_filter.hpp>

namespace {

using vectors::CollisionFilter;
using vectors::ShouldCollide;

constexpr CollisionFilter Filter(std::uint32_t category, std::uint32_t mask,
                                 std::int32_t group = 0) noexcept {
    CollisionFilter filter{};
    filter.categoryBits = category;
    filter.maskBits = mask;
    filter.groupIndex = group;
    return filter;
}

} // namespace

TEST_CASE("default collision filters always collide", "[collision][filter]") {
    const CollisionFilter defaults{};
    REQUIRE(defaults.categoryBits == 0x00000001U);
    REQUIRE(defaults.maskBits == 0xFFFFFFFFU);
    REQUIRE(defaults.groupIndex == 0);
    REQUIRE(ShouldCollide(defaults, defaults));
    REQUIRE(ShouldCollide(defaults, CollisionFilter{}));
}

TEST_CASE("category and mask bits require mutual acceptance", "[collision][filter]") {
    const CollisionFilter categoryA = Filter(0x00000001U, 0x00000002U);
    const CollisionFilter categoryB = Filter(0x00000002U, 0x00000001U);
    REQUIRE(ShouldCollide(categoryA, categoryB));
    REQUIRE(ShouldCollide(categoryB, categoryA));

    const CollisionFilter categoryC = Filter(0x00000004U, 0xFFFFFFFFU);
    REQUIRE_FALSE(ShouldCollide(categoryA, categoryC));
    REQUIRE_FALSE(ShouldCollide(categoryC, categoryA));

    const CollisionFilter oneSidedA = Filter(0x00000001U, 0x00000002U);
    const CollisionFilter oneSidedB = Filter(0x00000002U, 0x00000004U);
    REQUIRE_FALSE(ShouldCollide(oneSidedA, oneSidedB));
    REQUIRE_FALSE(ShouldCollide(oneSidedB, oneSidedA));

    const CollisionFilter zeroMask = Filter(0x00000001U, 0x00000000U);
    REQUIRE_FALSE(ShouldCollide(zeroMask, categoryA));
    REQUIRE_FALSE(ShouldCollide(categoryA, zeroMask));

    const CollisionFilter zeroCategory = Filter(0x00000000U, 0xFFFFFFFFU);
    REQUIRE_FALSE(ShouldCollide(zeroCategory, categoryA));
    REQUIRE_FALSE(ShouldCollide(zeroCategory, zeroCategory));
}

TEST_CASE("same group index overrides category and mask rules", "[collision][filter]") {
    const CollisionFilter positiveA = Filter(0x00000001U, 0x00000000U, 7);
    const CollisionFilter positiveB = Filter(0x00000002U, 0x00000000U, 7);
    REQUIRE(ShouldCollide(positiveA, positiveB));
    REQUIRE(ShouldCollide(positiveB, positiveA));

    const CollisionFilter negativeA = Filter(0xFFFFFFFFU, 0xFFFFFFFFU, -3);
    const CollisionFilter negativeB = Filter(0xFFFFFFFFU, 0xFFFFFFFFU, -3);
    REQUIRE_FALSE(ShouldCollide(negativeA, negativeB));

    const CollisionFilter differingPositive = Filter(0x00000001U, 0x00000001U, 7);
    const CollisionFilter differingNegative = Filter(0x00000001U, 0x00000001U, -3);
    const CollisionFilter zeroGroup = Filter(0x00000001U, 0x00000001U, 0);
    // Only equal non-zero groups take the override; group 0 falls back to bits.
    REQUIRE(ShouldCollide(differingPositive, zeroGroup));
    REQUIRE(ShouldCollide(differingNegative, zeroGroup));

    const CollisionFilter otherGroup = Filter(0x00000001U, 0x00000001U, 8);
    REQUIRE_FALSE(ShouldCollide(positiveA, otherGroup));
    REQUIRE(ShouldCollide(positiveA, differingPositive));
}

TEST_CASE("should collide is symmetric and constexpr usable", "[collision][filter]") {
    static_assert(ShouldCollide(CollisionFilter{}, CollisionFilter{}));
    static_assert(!ShouldCollide(Filter(0x1U, 0x1U, -2), Filter(0x1U, 0x1U, -2)));
    static_assert(ShouldCollide(Filter(0x1U, 0x1U, 2), Filter(0x2U, 0x2U, 2)));

    const CollisionFilter filters[] = {
        Filter(0x1U, 0x2U, 0),   Filter(0x2U, 0x1U, 0), Filter(0x1U, 0x0U, 0),
        Filter(0x1U, 0x1U, 5),   Filter(0x2U, 0x0U, 5), Filter(0x1U, 0x1U, -5),
        Filter(0x2U, 0x2U, -5),  Filter(0x0U, 0x1U, 0), Filter(0x7U, 0x3U, 12),
        Filter(0x4U, 0x4U, -12),
    };
    for (const CollisionFilter& a : filters) {
        for (const CollisionFilter& b : filters) {
            REQUIRE(ShouldCollide(a, b) == ShouldCollide(b, a));
        }
    }
}
