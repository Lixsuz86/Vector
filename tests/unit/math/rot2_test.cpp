#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cstdint>
#include <type_traits>

#include <vectors/math/rot2.hpp>

#include "near.hpp"

namespace {

using vectors::IsNearlyZero;
using vectors::kAngleTolerance;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::kTwoPi;
using vectors::Real;
using vectors::Rot2;
using vectors::Vec2;
using vectors::WrapAngle;
using vectors::tests::Near;

static_assert(std::is_trivially_copyable_v<Rot2>, "Rot2 must stay a value type");
static_assert(std::is_standard_layout_v<Rot2>, "Rot2 must stay standard layout");
static_assert(sizeof(Rot2) == 2U * sizeof(Real), "Rot2 must stay a cosine/sine pair");

} // namespace

TEST_CASE("Rot2 default construction is identity", "[math][rot2]") {
    const Rot2 identity;
    REQUIRE(Near(identity.Cos(), 1.0F, kMathTolerance));
    REQUIRE(Near(identity.Sin(), 0.0F, kMathTolerance));
    REQUIRE(IsNearlyZero(identity.Angle(), kAngleTolerance));

    const Vec2 rotated = identity * Vec2{1.5F, -2.0F};
    REQUIRE(Near(rotated.x, 1.5F, kMathTolerance));
    REQUIRE(Near(rotated.y, -2.0F, kMathTolerance));
}

TEST_CASE("Rot2 builds from an existing cosine/sine pair without trig round-trip", "[math][rot2]") {
    const Rot2 original = Rot2::FromAngle(1.2345F);
    const Rot2 rebuilt = Rot2::FromCosSin(original.Cos(), original.Sin());
    REQUIRE(std::bit_cast<std::uint32_t>(rebuilt.Cos()) ==
            std::bit_cast<std::uint32_t>(original.Cos()));
    REQUIRE(std::bit_cast<std::uint32_t>(rebuilt.Sin()) ==
            std::bit_cast<std::uint32_t>(original.Sin()));
    const Rot2 identity = Rot2::FromCosSin(1.0F, 0.0F);
    REQUIRE(Near(identity.Cos(), 1.0F, kMathTolerance));
    REQUIRE(Near(identity.Sin(), 0.0F, kMathTolerance));
}

TEST_CASE("Rot2 rotates counter-clockwise and composes/inverts", "[math][rot2]") {
    const Rot2 quarterTurn = Rot2::FromAngle(kHalfPi);
    REQUIRE(Near(quarterTurn.Cos(), 0.0F, kMathTolerance));
    REQUIRE(Near(quarterTurn.Sin(), 1.0F, kMathTolerance));

    const Vec2 rotated = quarterTurn * Vec2{1.0F, 0.0F};
    REQUIRE(Near(rotated.x, 0.0F, kMathTolerance));
    REQUIRE(Near(rotated.y, 1.0F, kMathTolerance));

    const Rot2 a = Rot2::FromAngle(0.6F);
    const Rot2 b = Rot2::FromAngle(-1.1F);
    const Rot2 combined = a * b;
    REQUIRE(IsNearlyZero(WrapAngle(combined.Angle() - WrapAngle(0.6F - 1.1F)), kAngleTolerance));

    const Rot2 identity = a * a.Inverse();
    REQUIRE(Near(identity.Cos(), 1.0F, kMathTolerance));
    REQUIRE(Near(identity.Sin(), 0.0F, kMathTolerance));

    const Rot2 alsoIdentity = a.Inverse() * a;
    REQUIRE(Near(alsoIdentity.Cos(), 1.0F, kMathTolerance));
    REQUIRE(Near(alsoIdentity.Sin(), 0.0F, kMathTolerance));

    // Unit length must hold for any angle and its inverse.
    const Vec2 inverseRotated = a.Inverse() * (a * Vec2{2.0F, -3.0F});
    REQUIRE(Near(inverseRotated.x, 2.0F, kMathTolerance));
    REQUIRE(Near(inverseRotated.y, -3.0F, kMathTolerance));
}

TEST_CASE("Rot2 angle stays in [-pi, pi) across boundaries and periods", "[math][rot2]") {
    const Real inputs[] = {
        0.0F,    0.25F,       -0.25F,       kHalfPi, -kHalfPi, kPi,   -kPi,   kTwoPi,
        -kTwoPi, kPi + 0.25F, -kPi - 0.25F, 5.5F,    -5.5F,    31.0F, -31.0F,
    };

    for (const Real input : inputs) {
        const Rot2 rotation = Rot2::FromAngle(input);
        const Real angle = rotation.Angle();

        REQUIRE(angle >= -kPi);
        REQUIRE(angle < kPi);
        REQUIRE(IsNearlyZero(WrapAngle(angle - WrapAngle(input)), kAngleTolerance));
        REQUIRE(Near(rotation.Cos() * rotation.Cos() + rotation.Sin() * rotation.Sin(), 1.0F,
                     kMathTolerance));
    }
}
