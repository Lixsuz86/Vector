#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstring>
#include <limits>

#include <vectors/dynamics/material.hpp>

#include "near.hpp"

namespace {

using vectors::IsValidMaterial;
using vectors::kDefaultFriction;
using vectors::kDefaultRestitution;
using vectors::kMathTolerance;
using vectors::MakeMaterial;
using vectors::Material;
using vectors::MaterialError;
using vectors::MaterialErrorName;
using vectors::MixFriction;
using vectors::MixRestitution;
using vectors::Real;
using vectors::tests::Near;

constexpr Real kTightTolerance = 1.0e-6F;

} // namespace

TEST_CASE("material defaults and validation follow the documented ranges", "[dynamics][material]") {
    const Material defaults{};
    REQUIRE(Near(defaults.friction, kDefaultFriction, kTightTolerance));
    REQUIRE(Near(defaults.restitution, kDefaultRestitution, kTightTolerance));
    REQUIRE(IsValidMaterial(defaults));

    const auto valid = MakeMaterial(0.75F, 0.25F);
    REQUIRE(valid.Ok());
    REQUIRE(valid.error == MaterialError::None);
    REQUIRE(Near(valid.material.friction, 0.75F, kMathTolerance));
    REQUIRE(Near(valid.material.restitution, 0.25F, kMathTolerance));

    REQUIRE(MakeMaterial(0.0F, 0.0F).Ok());
    REQUIRE(MakeMaterial(3.0F, 1.0F).Ok());

    REQUIRE(MakeMaterial(-0.001F, 0.0F).error == MaterialError::InvalidFriction);
    REQUIRE(MakeMaterial(0.5F, -0.001F).error == MaterialError::InvalidRestitution);
    REQUIRE(MakeMaterial(0.5F, 1.001F).error == MaterialError::InvalidRestitution);
    REQUIRE(MakeMaterial(std::numeric_limits<Real>::quiet_NaN(), 0.0F).error ==
            MaterialError::NonFiniteValue);
    REQUIRE(MakeMaterial(0.5F, std::numeric_limits<Real>::infinity()).error ==
            MaterialError::NonFiniteValue);

    Material invalid{};
    invalid.friction = -1.0F;
    REQUIRE_FALSE(IsValidMaterial(invalid));
    invalid.friction = 0.5F;
    invalid.restitution = 1.5F;
    REQUIRE_FALSE(IsValidMaterial(invalid));

    REQUIRE(std::strlen(MaterialErrorName(MaterialError::None)) > 0U);
    REQUIRE(std::strlen(MaterialErrorName(MaterialError::NonFiniteValue)) > 0U);
    REQUIRE(std::strlen(MaterialErrorName(MaterialError::InvalidFriction)) > 0U);
    REQUIRE(std::strlen(MaterialErrorName(MaterialError::InvalidRestitution)) > 0U);
}

TEST_CASE("material mixing uses max restitution and geometric mean friction",
          "[dynamics][material]") {
    const Material a{0.25F, 0.2F};
    const Material b{0.81F, 0.7F};

    REQUIRE(Near(MixFriction(a, b), 0.45F, kTightTolerance));
    REQUIRE(Near(MixFriction(b, a), 0.45F, kTightTolerance));
    REQUIRE(Near(MixRestitution(a, b), 0.7F, kTightTolerance));
    REQUIRE(Near(MixRestitution(b, a), 0.7F, kTightTolerance));

    const Material frictionless{0.0F, 0.1F};
    REQUIRE(Near(MixFriction(frictionless, b), 0.0F, kTightTolerance));
    REQUIRE(Near(MixRestitution(frictionless, Material{0.5F, 0.9F}), 0.9F, kTightTolerance));
}
