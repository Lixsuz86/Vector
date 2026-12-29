#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <span>
#include <type_traits>

#include <vectors/collision/shapes.hpp>

#include "near.hpp"

namespace {

using vectors::AABB2;
using vectors::ComputeWorldAabb;
using vectors::ConvexPolygon;
using vectors::IsValidShape;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::kPositionTolerance;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakePolygon;
using vectors::Real;
using vectors::Rot2;
using vectors::ShapeError;
using vectors::ShapeErrorName;
using vectors::ShapeType;
using vectors::Transform2;
using vectors::Vec2;
using vectors::tests::Near;

static_assert(std::is_trivially_copyable_v<vectors::Shape>, "Shape must be a value type");
static_assert(std::is_trivially_copyable_v<ConvexPolygon>, "Polygon must be a value type");

[[nodiscard]] bool NearVec(const Vec2& actual, const Vec2& expected, Real tolerance) {
    return Near(actual.x, expected.x, tolerance) && Near(actual.y, expected.y, tolerance);
}

} // namespace

TEST_CASE("shape factories validate scalar inputs", "[collision][shapes]") {
    const auto circle = MakeCircle(2.5F);
    REQUIRE(circle.Ok());
    REQUIRE(circle.shape.type == ShapeType::Circle);
    REQUIRE(Near(circle.shape.circle.radius, 2.5F, kMathTolerance));
    REQUIRE(IsValidShape(circle.shape));

    REQUIRE(MakeCircle(0.0F).error == ShapeError::InvalidRadius);
    REQUIRE(MakeCircle(-1.0F).error == ShapeError::InvalidRadius);
    REQUIRE(MakeCircle(std::numeric_limits<Real>::quiet_NaN()).error == ShapeError::NonFiniteValue);
    REQUIRE(MakeCircle(std::numeric_limits<Real>::infinity()).error == ShapeError::NonFiniteValue);
    REQUIRE_FALSE(MakeCircle(-1.0F).Ok());
    REQUIRE(ShapeErrorName(ShapeError::InvalidRadius) != nullptr);

    const auto box = MakeBox(1.5F, 0.5F);
    REQUIRE(box.Ok());
    REQUIRE(box.shape.type == ShapeType::Box);
    REQUIRE(IsValidShape(box.shape));
    REQUIRE(MakeBox(0.0F, 1.0F).error == ShapeError::InvalidHalfExtents);
    REQUIRE(MakeBox(1.0F, -1.0F).error == ShapeError::InvalidHalfExtents);
    REQUIRE(MakeBox(std::numeric_limits<Real>::infinity(), 1.0F).error ==
            ShapeError::NonFiniteValue);
    REQUIRE_FALSE(IsValidShape(vectors::Shape{}));
}

TEST_CASE("polygon factory accepts convex input and rejects invalid polygons",
          "[collision][shapes]") {
    const std::array<Vec2, 3> triangle = {Vec2{0.0F, 0.0F}, Vec2{2.0F, 0.0F}, Vec2{0.0F, 2.0F}};
    const auto ccw = MakePolygon(triangle);
    REQUIRE(ccw.Ok());
    REQUIRE(ccw.shape.type == ShapeType::ConvexPolygon);
    REQUIRE(ccw.shape.polygon.vertexCount == 3U);
    REQUIRE(IsValidShape(ccw.shape));

    const std::array<Vec2, 3> clockwise = {Vec2{0.0F, 0.0F}, Vec2{0.0F, 2.0F}, Vec2{2.0F, 0.0F}};
    const auto normalized = MakePolygon(clockwise);
    REQUIRE(normalized.Ok());
    REQUIRE((normalized.shape.polygon.vertices[0].y < normalized.shape.polygon.vertices[1].y ||
             Near(normalized.shape.polygon.vertices[0].y, 0.0F, kMathTolerance)));

    const std::array<Vec2, 2> twoPoints = {Vec2{0.0F, 0.0F}, Vec2{1.0F, 0.0F}};
    REQUIRE(MakePolygon(twoPoints).error == ShapeError::TooFewVertices);

    std::array<Vec2, vectors::kMaxPolygonVertices + 1U> tooMany{};
    for (std::size_t i = 0U; i < tooMany.size(); ++i) {
        const Real angle =
            vectors::kTwoPi * static_cast<Real>(i) / static_cast<Real>(tooMany.size());
        tooMany[i] = Vec2{std::cos(angle), std::sin(angle)};
    }
    REQUIRE(MakePolygon(tooMany).error == ShapeError::TooManyVertices);

    const std::array<Vec2, 3> collinear = {Vec2{0.0F, 0.0F}, Vec2{1.0F, 1.0F}, Vec2{2.0F, 2.0F}};
    REQUIRE(MakePolygon(collinear).error == ShapeError::DegeneratePolygon);

    const std::array<Vec2, 4> concave = {Vec2{0.0F, 0.0F}, Vec2{2.0F, 0.0F}, Vec2{0.5F, 0.5F},
                                         Vec2{0.0F, 2.0F}};
    REQUIRE(MakePolygon(concave).error == ShapeError::NonConvexPolygon);

    const std::array<Vec2, 3> nonFinite = {
        Vec2{0.0F, 0.0F}, Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}, Vec2{0.0F, 1.0F}};
    REQUIRE(MakePolygon(nonFinite).error == ShapeError::NonFiniteValue);
}

TEST_CASE("world AABBs match transformed geometry", "[collision][shapes]") {
    const auto circle = MakeCircle(1.0F);
    REQUIRE(circle.Ok());
    const AABB2 circleAabb = ComputeWorldAabb(circle.shape, Transform2{Rot2{}, Vec2{3.0F, -2.0F}});
    REQUIRE(NearVec(circleAabb.min, Vec2{2.0F, -3.0F}, kPositionTolerance));
    REQUIRE(NearVec(circleAabb.max, Vec2{4.0F, -1.0F}, kPositionTolerance));

    const auto box = MakeBox(2.0F, 1.0F);
    REQUIRE(box.Ok());
    const AABB2 axisAligned = ComputeWorldAabb(box.shape, Transform2{});
    REQUIRE(NearVec(axisAligned.min, Vec2{-2.0F, -1.0F}, kPositionTolerance));
    REQUIRE(NearVec(axisAligned.max, Vec2{2.0F, 1.0F}, kPositionTolerance));

    const AABB2 rotated = ComputeWorldAabb(box.shape, Transform2{Rot2::FromAngle(kHalfPi), Vec2{}});
    REQUIRE(NearVec(rotated.min, Vec2{-1.0F, -2.0F}, kPositionTolerance));
    REQUIRE(NearVec(rotated.max, Vec2{1.0F, 2.0F}, kPositionTolerance));

    const std::array<Vec2, 3> triangle = {Vec2{0.0F, 0.0F}, Vec2{2.0F, 0.0F}, Vec2{0.0F, 1.0F}};
    const auto polygon = MakePolygon(triangle);
    REQUIRE(polygon.Ok());
    const AABB2 polygonAabb =
        ComputeWorldAabb(polygon.shape, Transform2{Rot2{}, Vec2{-1.0F, 4.0F}});
    REQUIRE(NearVec(polygonAabb.min, Vec2{-1.0F, 4.0F}, kPositionTolerance));
    REQUIRE(NearVec(polygonAabb.max, Vec2{1.0F, 5.0F}, kPositionTolerance));
}
