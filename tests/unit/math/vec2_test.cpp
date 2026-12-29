#include <catch2/catch_test_macros.hpp>

#include <type_traits>

#include <vectors/math/vec2.hpp>

#include "near.hpp"

namespace {

using vectors::Cross;
using vectors::Dot;
using vectors::kMathTolerance;
using vectors::Real;
using vectors::Vec2;
using vectors::tests::Near;

static_assert(std::is_trivially_copyable_v<Vec2>, "Vec2 must stay a value type");
static_assert(std::is_standard_layout_v<Vec2>, "Vec2 must stay standard layout");
static_assert(sizeof(Vec2) == 2U * sizeof(Real), "Vec2 must not carry extra fields");

} // namespace

TEST_CASE("Vec2 arithmetic and products match analytic values", "[math][vec2]") {
    const Vec2 a{3.0F, 4.0F};
    const Vec2 b{-4.0F, 3.0F};

    const Vec2 sum = a + b;
    REQUIRE(Near(sum.x, -1.0F, kMathTolerance));
    REQUIRE(Near(sum.y, 7.0F, kMathTolerance));

    const Vec2 difference = a - b;
    REQUIRE(Near(difference.x, 7.0F, kMathTolerance));
    REQUIRE(Near(difference.y, 1.0F, kMathTolerance));

    const Vec2 negated = -a;
    REQUIRE(Near(negated.x, -3.0F, kMathTolerance));
    REQUIRE(Near(negated.y, -4.0F, kMathTolerance));

    const Vec2 scaled = a * 2.0F;
    REQUIRE(Near(scaled.x, 6.0F, kMathTolerance));
    REQUIRE(Near(scaled.y, 8.0F, kMathTolerance));

    const Vec2 scaledLeft = 0.5F * a;
    REQUIRE(Near(scaledLeft.x, 1.5F, kMathTolerance));
    REQUIRE(Near(scaledLeft.y, 2.0F, kMathTolerance));

    const Vec2 divided = a / 2.0F;
    REQUIRE(Near(divided.x, 1.5F, kMathTolerance));
    REQUIRE(Near(divided.y, 2.0F, kMathTolerance));

    // Orthogonal vectors: dot is zero and cross magnitude is the product of lengths (5 * 5).
    REQUIRE(Near(Dot(a, b), 0.0F, kMathTolerance));
    REQUIRE(Near(Cross(a, b), 25.0F, kMathTolerance));

    const Vec2 scalarCross = Cross(2.0F, a);
    REQUIRE(Near(scalarCross.x, -8.0F, kMathTolerance));
    REQUIRE(Near(scalarCross.y, 6.0F, kMathTolerance));

    const Vec2 vectorCross = Cross(a, 2.0F);
    REQUIRE(Near(vectorCross.x, 8.0F, kMathTolerance));
    REQUIRE(Near(vectorCross.y, -6.0F, kMathTolerance));
}

TEST_CASE("Vec2 length and normalization follow the 3-4-5 triangle", "[math][vec2]") {
    const Vec2 a{3.0F, 4.0F};
    REQUIRE(Near(a.LengthSquared(), 25.0F, kMathTolerance));
    REQUIRE(Near(a.Length(), 5.0F, kMathTolerance));

    const Vec2 unit = a.NormalizedOrZero();
    REQUIRE(Near(unit.x, 0.6F, kMathTolerance));
    REQUIRE(Near(unit.y, 0.8F, kMathTolerance));

    const Vec2 zero = Vec2{}.NormalizedOrZero();
    REQUIRE(Near(zero.x, 0.0F, kMathTolerance));
    REQUIRE(Near(zero.y, 0.0F, kMathTolerance));
}

TEST_CASE("Vec2 compound assignment modifies only the left operand", "[math][vec2]") {
    Vec2 value{1.0F, 2.0F};
    const Vec2 other{4.0F, -1.0F};

    value += other;
    REQUIRE(Near(value.x, 5.0F, kMathTolerance));
    REQUIRE(Near(value.y, 1.0F, kMathTolerance));

    value -= other;
    REQUIRE(Near(value.x, 1.0F, kMathTolerance));
    REQUIRE(Near(value.y, 2.0F, kMathTolerance));

    value *= 3.0F;
    REQUIRE(Near(value.x, 3.0F, kMathTolerance));
    REQUIRE(Near(value.y, 6.0F, kMathTolerance));

    value /= 3.0F;
    REQUIRE(Near(value.x, 1.0F, kMathTolerance));
    REQUIRE(Near(value.y, 2.0F, kMathTolerance));

    REQUIRE(Near(other.x, 4.0F, kMathTolerance));
    REQUIRE(Near(other.y, -1.0F, kMathTolerance));
}
