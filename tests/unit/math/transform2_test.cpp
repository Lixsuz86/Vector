#include <catch2/catch_test_macros.hpp>

#include <type_traits>

#include <vectors/math/transform2.hpp>

#include "near.hpp"

namespace {

using vectors::IsNearlyZero;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::Real;
using vectors::Rot2;
using vectors::Transform2;
using vectors::Vec2;
using vectors::WrapAngle;
using vectors::tests::Near;

static_assert(std::is_trivially_copyable_v<Transform2>, "Transform2 must stay a value type");
static_assert(std::is_standard_layout_v<Transform2>, "Transform2 must stay standard layout");
static_assert(sizeof(Transform2) == 4U * sizeof(Real),
              "Transform2 must contain only rotation and translation");

} // namespace

TEST_CASE("Transform2 identity leaves points unchanged", "[math][transform2]") {
    const Transform2 identity;
    const Vec2 point{3.0F, -4.0F};

    const Vec2 transformed = identity.TransformPoint(point);
    REQUIRE(Near(transformed.x, point.x, kMathTolerance));
    REQUIRE(Near(transformed.y, point.y, kMathTolerance));

    const Vec2 roundTrip = identity.InverseTransformPoint(transformed);
    REQUIRE(Near(roundTrip.x, point.x, kMathTolerance));
    REQUIRE(Near(roundTrip.y, point.y, kMathTolerance));
}

TEST_CASE("Transform2 maps points with rotation followed by translation", "[math][transform2]") {
    const Transform2 transform{Rot2::FromAngle(kHalfPi), Vec2{2.0F, -3.0F}};
    const Vec2 transformed = transform.TransformPoint(Vec2{1.0F, 0.0F});

    // Quarter turn maps (1, 0) to (0, 1); translation then gives (2, -2).
    REQUIRE(Near(transformed.x, 2.0F, kMathTolerance));
    REQUIRE(Near(transformed.y, -2.0F, kMathTolerance));

    const Vec2 back = transform.InverseTransformPoint(transformed);
    REQUIRE(Near(back.x, 1.0F, kMathTolerance));
    REQUIRE(Near(back.y, 0.0F, kMathTolerance));
}

TEST_CASE("Transform2 compose and inverse round-trip", "[math][transform2]") {
    const Transform2 a{Rot2::FromAngle(0.6F), Vec2{2.0F, -1.0F}};
    const Transform2 b{Rot2::FromAngle(-1.1F), Vec2{-0.5F, 3.0F}};
    const Transform2 c{Rot2::FromAngle(2.4F), Vec2{1.25F, 0.75F}};
    const Vec2 point{1.3F, -2.2F};

    const Vec2 leftAssociated = (a * b) * point;
    const Vec2 rightAssociated = a * (b * point);
    REQUIRE(Near(leftAssociated.x, rightAssociated.x, kMathTolerance));
    REQUIRE(Near(leftAssociated.y, rightAssociated.y, kMathTolerance));

    const Vec2 abcLeft = ((a * b) * c) * point;
    const Vec2 abcRight = (a * (b * c)) * point;
    REQUIRE(Near(abcLeft.x, abcRight.x, kMathTolerance));
    REQUIRE(Near(abcLeft.y, abcRight.y, kMathTolerance));

    const Vec2 composed = (a * b) * point;
    const Vec2 stepwise = a.TransformPoint(b.TransformPoint(point));
    REQUIRE(Near(composed.x, stepwise.x, kMathTolerance));
    REQUIRE(Near(composed.y, stepwise.y, kMathTolerance));

    const Vec2 inverseApplied = a.Inverse() * a.TransformPoint(point);
    REQUIRE(Near(inverseApplied.x, point.x, kMathTolerance));
    REQUIRE(Near(inverseApplied.y, point.y, kMathTolerance));

    const Vec2 forwardApplied = a * a.InverseTransformPoint(point);
    REQUIRE(Near(forwardApplied.x, point.x, kMathTolerance));
    REQUIRE(Near(forwardApplied.y, point.y, kMathTolerance));

    const Transform2 identity = a * a.Inverse();
    REQUIRE(Near(identity.Rotation().Cos(), 1.0F, kMathTolerance));
    REQUIRE(Near(identity.Rotation().Sin(), 0.0F, kMathTolerance));
    REQUIRE(Near(identity.Translation().x, 0.0F, kMathTolerance));
    REQUIRE(Near(identity.Translation().y, 0.0F, kMathTolerance));

    // Inverse angle should cancel the original angle modulo 2*pi.
    REQUIRE(IsNearlyZero(WrapAngle(a.Rotation().Angle() + a.Inverse().Rotation().Angle()),
                         kMathTolerance));
}
