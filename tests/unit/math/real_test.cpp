#include <catch2/catch_test_macros.hpp>

#include <limits>
#include <type_traits>

#include <vectors/math/real.hpp>

#include "near.hpp"

namespace {

using vectors::IsNearlyEqual;
using vectors::IsNearlyZero;
using vectors::kAngleTolerance;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::kPositionTolerance;
using vectors::kTwoPi;
using vectors::Real;
using vectors::WrapAngle;
using vectors::tests::Near;

static_assert(std::is_same_v<Real, float>, "Real must be float");
static_assert(sizeof(Real) == sizeof(float), "Real must stay single precision");

} // namespace

TEST_CASE("Real constants and tolerances have named values", "[math][real]") {
    REQUIRE(Near(kPi, 3.14159265358979323846F, kMathTolerance));
    REQUIRE(Near(kHalfPi, kPi * 0.5F, kMathTolerance));
    REQUIRE(Near(kTwoPi, kPi * 2.0F, kMathTolerance));

    REQUIRE(kMathTolerance > 0.0F);
    REQUIRE(kAngleTolerance > 0.0F);
    REQUIRE(kPositionTolerance > 0.0F);
}

TEST_CASE("angle wrapping maps into [-pi, pi)", "[math][real]") {
    struct Case {
        Real input;
        Real expected;
    };

    const Case cases[] = {
        {0.0F, 0.0F},
        {0.5F, 0.5F},
        {-0.5F, -0.5F},
        {kHalfPi, kHalfPi},
        {-kHalfPi, -kHalfPi},
        {kPi, -kPi},
        {-kPi, -kPi},
        {kTwoPi, 0.0F},
        {-kTwoPi, 0.0F},
        {kPi + 0.25F, -kPi + 0.25F},
        {-kPi - 0.25F, kPi - 0.25F},
    };

    for (const Case& testCase : cases) {
        const Real wrapped = WrapAngle(testCase.input);
        REQUIRE(wrapped >= -kPi);
        REQUIRE(wrapped < kPi);
        // Compare on the circle so the shared +pi/-pi boundary is not a false failure.
        REQUIRE(IsNearlyZero(WrapAngle(wrapped - testCase.expected), kAngleTolerance));
    }

    REQUIRE(IsNearlyZero(WrapAngle(3.0F * kPi + kPi), kAngleTolerance));
    REQUIRE(IsNearlyZero(WrapAngle(-3.0F * kPi - kPi), kAngleTolerance));
}

TEST_CASE("non-finite angles propagate as NaN", "[math][real]") {
    const Real nan = std::numeric_limits<Real>::quiet_NaN();
    const Real infinity = std::numeric_limits<Real>::infinity();

    REQUIRE(std::isnan(WrapAngle(nan)));
    REQUIRE(std::isnan(WrapAngle(infinity)));
    REQUIRE(std::isnan(WrapAngle(-infinity)));
}

TEST_CASE("tolerance helpers use absolute tolerance without equality", "[math][real]") {
    const Real inside = 1.0F + kMathTolerance * 0.5F;
    const Real outside = 1.0F + kMathTolerance * 2.0F;
    const Real negative = -kMathTolerance * 0.5F;

    REQUIRE(IsNearlyEqual(1.0F, inside, kMathTolerance));
    REQUIRE_FALSE(IsNearlyEqual(1.0F, outside, kMathTolerance));
    REQUIRE(IsNearlyEqual(-1.0F, -1.0F - kMathTolerance * 0.5F, kMathTolerance));
    REQUIRE(IsNearlyEqual(inside, 1.0F, kMathTolerance));

    REQUIRE(IsNearlyZero(0.0F, kMathTolerance));
    REQUIRE(IsNearlyZero(negative, kMathTolerance));
    REQUIRE_FALSE(IsNearlyZero(outside, kMathTolerance));

    REQUIRE_FALSE(IsNearlyEqual(0.0F, 0.0F, -kMathTolerance));
    REQUIRE_FALSE(IsNearlyEqual(std::numeric_limits<Real>::quiet_NaN(), 0.0F, kMathTolerance));
}
