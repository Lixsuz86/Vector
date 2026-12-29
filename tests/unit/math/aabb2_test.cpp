#include <catch2/catch_test_macros.hpp>

#include <type_traits>

#include <vectors/math/aabb2.hpp>

#include "near.hpp"

namespace {

using vectors::AABB2;
using vectors::kMathTolerance;
using vectors::Vec2;
using vectors::tests::Near;

static_assert(std::is_trivially_copyable_v<AABB2>, "AABB2 must stay a value type");
static_assert(std::is_standard_layout_v<AABB2>, "AABB2 must stay standard layout");

} // namespace

TEST_CASE("AABB2 overlap includes touching boundaries", "[math][aabb2]") {
    const AABB2 a{Vec2{-1.0F, -2.0F}, Vec2{3.0F, 4.0F}};
    const AABB2 overlapping{Vec2{2.0F, 1.0F}, Vec2{5.0F, 6.0F}};
    const AABB2 touchingEdge{Vec2{3.0F, -1.0F}, Vec2{5.0F, 1.0F}};
    const AABB2 separatedX{Vec2{3.5F, 0.0F}, Vec2{5.0F, 1.0F}};
    const AABB2 separatedY{Vec2{0.0F, 4.5F}, Vec2{1.0F, 5.0F}};

    REQUIRE(a.Overlaps(overlapping));
    REQUIRE(overlapping.Overlaps(a));
    REQUIRE(a.Overlaps(touchingEdge));
    REQUIRE(touchingEdge.Overlaps(a));
    REQUIRE_FALSE(a.Overlaps(separatedX));
    REQUIRE_FALSE(a.Overlaps(separatedY));
}

TEST_CASE("AABB2 merge returns the enclosing box", "[math][aabb2]") {
    const AABB2 a{Vec2{-1.0F, -2.0F}, Vec2{3.0F, 4.0F}};
    const AABB2 b{Vec2{2.0F, 1.0F}, Vec2{5.0F, 6.0F}};

    const AABB2 merged = a.Merged(b);
    REQUIRE(Near(merged.min.x, -1.0F, kMathTolerance));
    REQUIRE(Near(merged.min.y, -2.0F, kMathTolerance));
    REQUIRE(Near(merged.max.x, 5.0F, kMathTolerance));
    REQUIRE(Near(merged.max.y, 6.0F, kMathTolerance));

    REQUIRE(merged.Contains(a));
    REQUIRE(merged.Contains(b));
    REQUIRE(a.Merged(a).Contains(a));
}

TEST_CASE("AABB2 contains points and boxes inclusively", "[math][aabb2]") {
    const AABB2 outer{Vec2{-1.0F, -2.0F}, Vec2{3.0F, 4.0F}};
    const AABB2 inner{Vec2{0.0F, 0.0F}, Vec2{2.0F, 2.0F}};
    const AABB2 crossing{Vec2{2.0F, 1.0F}, Vec2{5.0F, 6.0F}};

    REQUIRE(outer.Contains(Vec2{0.0F, 0.0F}));
    REQUIRE(outer.Contains(Vec2{-1.0F, 4.0F}));
    REQUIRE_FALSE(outer.Contains(Vec2{3.1F, 0.0F}));
    REQUIRE_FALSE(outer.Contains(Vec2{0.0F, -2.1F}));

    REQUIRE(outer.Contains(inner));
    REQUIRE_FALSE(outer.Contains(crossing));
    REQUIRE_FALSE(inner.Contains(outer));
}
