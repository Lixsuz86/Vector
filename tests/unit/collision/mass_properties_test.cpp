#include <catch2/catch_test_macros.hpp>

#include <array>
#include <limits>

#include <vectors/collision/mass_properties.hpp>

#include "near.hpp"

namespace {

using vectors::ComputeMassProperties;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakePolygon;
using vectors::Real;
using vectors::ShapeError;
using vectors::Vec2;
using vectors::tests::Near;

} // namespace

TEST_CASE("circle and box mass properties match analytic formulas", "[collision][mass]") {
    const auto circleShape = MakeCircle(2.0F);
    REQUIRE(circleShape.Ok());
    const auto circle = ComputeMassProperties(circleShape.shape, 3.0F);
    REQUIRE(circle.Ok());
    const Real expectedCircleMass = 3.0F * kPi * 4.0F;
    REQUIRE(Near(circle.properties.mass, expectedCircleMass, kMathTolerance));
    REQUIRE(Near(circle.properties.inverseMass, 1.0F / expectedCircleMass, kMathTolerance));
    REQUIRE(
        Near(circle.properties.momentOfInertia, 0.5F * expectedCircleMass * 4.0F, kMathTolerance));
    REQUIRE(Near(circle.properties.centroid.x, 0.0F, kMathTolerance));
    REQUIRE(Near(circle.properties.centroid.y, 0.0F, kMathTolerance));

    const auto boxShape = MakeBox(2.0F, 1.0F);
    REQUIRE(boxShape.Ok());
    const auto box = ComputeMassProperties(boxShape.shape, 5.0F);
    REQUIRE(box.Ok());
    const Real expectedBoxMass = 5.0F * 4.0F * 2.0F;
    const Real expectedBoxInertia = expectedBoxMass * (4.0F * 4.0F + 2.0F * 2.0F) / 12.0F;
    REQUIRE(Near(box.properties.mass, expectedBoxMass, kMathTolerance));
    REQUIRE(Near(box.properties.momentOfInertia, expectedBoxInertia, kMathTolerance));
    REQUIRE(Near(box.properties.inverseMomentOfInertia, 1.0F / expectedBoxInertia, kMathTolerance));
}

TEST_CASE("polygon mass properties match rectangle formulas and centroid shift",
          "[collision][mass]") {
    const std::array<Vec2, 4> centered = {Vec2{-2.0F, -1.0F}, Vec2{2.0F, -1.0F}, Vec2{2.0F, 1.0F},
                                          Vec2{-2.0F, 1.0F}};
    const auto centeredShape = MakePolygon(centered);
    REQUIRE(centeredShape.Ok());
    const auto centeredMass = ComputeMassProperties(centeredShape.shape, 2.0F);
    REQUIRE(centeredMass.Ok());
    const Real expectedMass = 2.0F * 4.0F * 2.0F;
    const Real expectedInertia = expectedMass * (16.0F + 4.0F) / 12.0F;
    REQUIRE(Near(centeredMass.properties.mass, expectedMass, kMathTolerance));
    REQUIRE(Near(centeredMass.properties.momentOfInertia, expectedInertia, kMathTolerance));
    REQUIRE(Near(centeredMass.properties.centroid.x, 0.0F, kMathTolerance));
    REQUIRE(Near(centeredMass.properties.centroid.y, 0.0F, kMathTolerance));

    const std::array<Vec2, 4> shifted = {Vec2{3.0F, 4.0F}, Vec2{7.0F, 4.0F}, Vec2{7.0F, 6.0F},
                                         Vec2{3.0F, 6.0F}};
    const auto shiftedShape = MakePolygon(shifted);
    REQUIRE(shiftedShape.Ok());
    const auto shiftedMass = ComputeMassProperties(shiftedShape.shape, 2.0F);
    REQUIRE(shiftedMass.Ok());
    REQUIRE(Near(shiftedMass.properties.mass, expectedMass, kMathTolerance));
    REQUIRE(Near(shiftedMass.properties.momentOfInertia, expectedInertia, kMathTolerance));
    REQUIRE(Near(shiftedMass.properties.centroid.x, 5.0F, kMathTolerance));
    REQUIRE(Near(shiftedMass.properties.centroid.y, 5.0F, kMathTolerance));
}

TEST_CASE("mass properties reject invalid density and shapes", "[collision][mass]") {
    const auto box = MakeBox(1.0F, 1.0F);
    REQUIRE(box.Ok());
    REQUIRE(ComputeMassProperties(box.shape, 0.0F).error == ShapeError::InvalidDensity);
    REQUIRE(ComputeMassProperties(box.shape, -1.0F).error == ShapeError::InvalidDensity);
    REQUIRE(ComputeMassProperties(box.shape, std::numeric_limits<Real>::quiet_NaN()).error ==
            ShapeError::NonFiniteValue);

    const vectors::Shape invalid{};
    const auto invalidResult = ComputeMassProperties(invalid, 1.0F);
    REQUIRE_FALSE(invalidResult.Ok());
}
