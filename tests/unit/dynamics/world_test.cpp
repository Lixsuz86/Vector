#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include <vectors/collision/shapes.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/dynamics/material.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/world.hpp>

#include "near.hpp"

namespace {

using vectors::Body;
using vectors::BodyDef;
using vectors::BodyError;
using vectors::BodyErrorName;
using vectors::BodyId;
using vectors::BodyType;
using vectors::kDefaultGravity;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakeMaterial;
using vectors::Material;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::WorldStats;
using vectors::tests::Near;

constexpr Real kVelocityTolerance = 1.0e-4F;
constexpr Real kSmallTimeStep = 1.0F / 60.0F;
constexpr Real kAnalyticTolerance = 1.0e-4F;

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

BodyDef DynamicCircle(const Vec2& position, Real radius = 0.5F) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = CircleShape(radius);
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    return def;
}

BodyDef StaticBox(const Vec2& position, Real halfWidth = 1.0F, Real halfHeight = 1.0F) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = BoxShape(halfWidth, halfHeight);
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    return def;
}

} // namespace

TEST_CASE("world validates body definitions and reports explicit errors", "[dynamics][world]") {
    World world;
    REQUIRE(world.BodyCount() == 0U);
    REQUIRE(world.Step(kSmallTimeStep));

    BodyDef invalid = DynamicCircle(Vec2{0.0F, 0.0F});
    invalid.shape = Shape{};
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidShape);

    invalid = DynamicCircle(Vec2{0.0F, 0.0F});
    invalid.material.friction = -0.1F;
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidMaterial);

    invalid = DynamicCircle(Vec2{0.0F, 0.0F});
    invalid.density = 0.0F;
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidDensity);
    invalid.density = -2.0F;
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidDensity);
    invalid.density = std::numeric_limits<Real>::quiet_NaN();
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidDensity);

    invalid = DynamicCircle(Vec2{0.0F, 0.0F});
    invalid.linearDamping = -0.5F;
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidDamping);
    invalid.linearDamping = 0.0F;
    invalid.angularDamping = std::numeric_limits<Real>::infinity();
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidDamping);

    invalid = DynamicCircle(Vec2{0.0F, 0.0F});
    invalid.transform = Transform2{Rot2{}, Vec2{0.0F, std::numeric_limits<Real>::quiet_NaN()}};
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidTransform);

    invalid = DynamicCircle(Vec2{0.0F, 0.0F});
    invalid.linearVelocity = Vec2{std::numeric_limits<Real>::infinity(), 0.0F};
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidVelocity);
    invalid.linearVelocity = Vec2{};
    invalid.angularVelocity = std::numeric_limits<Real>::quiet_NaN();
    REQUIRE(world.AddBody(invalid).error == BodyError::InvalidVelocity);

    REQUIRE(world.BodyCount() == 0U);
    REQUIRE_FALSE(world.SetGravity(Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}));
    REQUIRE_FALSE(world.SetGravity(Vec2{0.0F, std::numeric_limits<Real>::infinity()}));
    const Vec2 gravity = world.Gravity();
    REQUIRE(Near(gravity.x, kDefaultGravity.x, kMathTolerance));
    REQUIRE(Near(gravity.y, kDefaultGravity.y, kMathTolerance));

    REQUIRE(std::strlen(BodyErrorName(BodyError::None)) > 0U);
    REQUIRE(std::strlen(BodyErrorName(BodyError::InvalidShape)) > 0U);
    REQUIRE(std::strlen(BodyErrorName(BodyError::InvalidMaterial)) > 0U);
    REQUIRE(std::strlen(BodyErrorName(BodyError::InvalidDensity)) > 0U);
    REQUIRE(std::strlen(BodyErrorName(BodyError::InvalidDamping)) > 0U);
    REQUIRE(std::strlen(BodyErrorName(BodyError::InvalidTransform)) > 0U);
    REQUIRE(std::strlen(BodyErrorName(BodyError::InvalidVelocity)) > 0U);
    REQUIRE(std::strlen(BodyErrorName(BodyError::HandleExhausted)) > 0U);
}

TEST_CASE("body mass properties depend on type while density is validated", "[dynamics][world]") {
    World world;

    const auto dynamic = world.AddBody(DynamicCircle(Vec2{0.0F, 0.0F}, 1.0F));
    REQUIRE(dynamic.Ok());
    const Body* body = world.GetBody(dynamic.id);
    REQUIRE(body != nullptr);
    const Real expectedMass = kPi;
    REQUIRE(Near(body->mass, expectedMass, kAnalyticTolerance));
    REQUIRE(Near(body->inverseMass, 1.0F / expectedMass, kAnalyticTolerance));
    REQUIRE(Near(body->momentOfInertia, 0.5F * expectedMass, kAnalyticTolerance));
    REQUIRE(Near(body->inverseMomentOfInertia, 2.0F / expectedMass, kAnalyticTolerance));

    BodyDef kinematicDef = DynamicCircle(Vec2{2.0F, 0.0F});
    kinematicDef.type = BodyType::Kinematic;
    const auto kinematic = world.AddBody(kinematicDef);
    REQUIRE(kinematic.Ok());
    const Body* kinematicBody = world.GetBody(kinematic.id);
    REQUIRE(kinematicBody != nullptr);
    REQUIRE(Near(kinematicBody->inverseMass, 0.0F, kMathTolerance));
    REQUIRE(Near(kinematicBody->inverseMomentOfInertia, 0.0F, kMathTolerance));
    REQUIRE(Near(kinematicBody->linearVelocity.x, 0.0F, kMathTolerance));

    BodyDef staticDef = StaticBox(Vec2{4.0F, 0.0F}, 2.0F, 1.0F);
    const auto ground = world.AddBody(staticDef);
    REQUIRE(ground.Ok());
    const Body* groundBody = world.GetBody(ground.id);
    REQUIRE(groundBody != nullptr);
    REQUIRE(Near(groundBody->inverseMass, 0.0F, kMathTolerance));
    REQUIRE(Near(groundBody->inverseMomentOfInertia, 0.0F, kMathTolerance));
    REQUIRE(Near(groundBody->mass, 0.0F, kMathTolerance));

    BodyDef invalidDensity = DynamicCircle(Vec2{0.0F, 0.0F});
    invalidDensity.type = BodyType::Static;
    invalidDensity.density = -1.0F;
    REQUIRE(world.AddBody(invalidDensity).error == BodyError::InvalidDensity);
}

TEST_CASE("handles invalidate removed bodies and bodies expose their state", "[dynamics][world]") {
    World world;
    const auto first = world.AddBody(DynamicCircle(Vec2{1.0F, 2.0F}));
    REQUIRE(first.Ok());
    REQUIRE(world.BodyCount() == 1U);
    REQUIRE(world.ContainsBody(first.id));
    REQUIRE(world.GetBody(first.id) != nullptr);

    REQUIRE(world.SetTransform(first.id, Transform2{Rot2::FromAngle(0.25F), Vec2{3.0F, 4.0F}}));
    REQUIRE(world.SetLinearVelocity(first.id, Vec2{1.5F, -2.5F}));
    REQUIRE(world.SetAngularVelocity(first.id, 0.75F));
    const auto material = MakeMaterial(0.9F, 0.4F);
    REQUIRE(material.Ok());
    REQUIRE(world.SetMaterial(first.id, material.material));

    const Body* body = world.GetBody(first.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near(body->transform.Translation().x, 3.0F, kAnalyticTolerance));
    REQUIRE(Near(body->transform.Translation().y, 4.0F, kAnalyticTolerance));
    REQUIRE(Near(body->linearVelocity.x, 1.5F, kAnalyticTolerance));
    REQUIRE(Near(body->linearVelocity.y, -2.5F, kAnalyticTolerance));
    REQUIRE(Near(body->angularVelocity, 0.75F, kAnalyticTolerance));
    REQUIRE(Near(body->material.friction, 0.9F, kAnalyticTolerance));
    REQUIRE(Near(body->material.restitution, 0.4F, kAnalyticTolerance));

    REQUIRE_FALSE(world.SetTransform(
        first.id, Transform2{Rot2{}, Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}}));
    REQUIRE_FALSE(
        world.SetLinearVelocity(first.id, Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}));
    REQUIRE_FALSE(world.SetAngularVelocity(first.id, std::numeric_limits<Real>::quiet_NaN()));
    Material invalidMaterial = material.material;
    invalidMaterial.friction = -1.0F;
    REQUIRE_FALSE(world.SetMaterial(first.id, invalidMaterial));

    REQUIRE(world.RemoveBody(first.id));
    REQUIRE_FALSE(world.RemoveBody(first.id));
    REQUIRE_FALSE(world.ContainsBody(first.id));
    REQUIRE(world.GetBody(first.id) == nullptr);
    REQUIRE(world.BodyCount() == 0U);
    REQUIRE_FALSE(world.SetTransform(first.id, Transform2{}));

    const auto second = world.AddBody(DynamicCircle(Vec2{0.0F, 0.0F}));
    REQUIRE(second.Ok());
    REQUIRE(second.id.Value() != first.id.Value());
}

TEST_CASE("invalid step sizes and gravity leave the world unchanged", "[dynamics][world]") {
    World world;
    const auto added = world.AddBody(DynamicCircle(Vec2{0.0F, 5.0F}));
    REQUIRE(added.Ok());

    REQUIRE_FALSE(world.Step(0.0F));
    REQUIRE_FALSE(world.Step(-0.25F));
    REQUIRE_FALSE(world.Step(std::numeric_limits<Real>::quiet_NaN()));
    REQUIRE_FALSE(world.Step(std::numeric_limits<Real>::infinity()));

    const Body* body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near(body->linearVelocity.y, 0.0F, kMathTolerance));
    REQUIRE(Near(body->transform.Translation().y, 5.0F, kMathTolerance));
}

TEST_CASE("forces, torques and impulses follow Newton-Euler relations", "[dynamics][world]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));

    const Real radius = 1.0F;
    const Real density = 2.0F;
    BodyDef def = DynamicCircle(Vec2{0.0F, 0.0F}, radius);
    def.density = density;
    def.linearDamping = 0.25F;
    def.angularDamping = 0.5F;
    const auto added = world.AddBody(def);
    REQUIRE(added.Ok());
    const Body* body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    const Real mass = body->mass;
    const Real inertia = body->momentOfInertia;

    REQUIRE(world.ApplyForce(added.id, Vec2{4.0F, 0.0F}));
    REQUIRE(world.ApplyTorque(added.id, 2.0F));
    REQUIRE(world.Step(kSmallTimeStep));
    body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    const Real expectedSpeed = (4.0F / mass) * kSmallTimeStep;
    const Real expectedDampedSpeed = expectedSpeed / (1.0F + 0.25F * kSmallTimeStep);
    const Real expectedOmega = (2.0F / inertia) * kSmallTimeStep;
    const Real expectedDampedOmega = expectedOmega / (1.0F + 0.5F * kSmallTimeStep);
    REQUIRE(Near(body->linearVelocity.x, expectedDampedSpeed, kVelocityTolerance));
    REQUIRE(Near(body->angularVelocity, expectedDampedOmega, kVelocityTolerance));
    REQUIRE(Near(body->force.x, 0.0F, kMathTolerance));
    REQUIRE(Near(body->torque, 0.0F, kMathTolerance));

    // A second step without new forces must not accelerate the body further.
    REQUIRE(world.Step(kSmallTimeStep));
    body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    const Real coastDamping = 1.0F / (1.0F + 0.25F * kSmallTimeStep);
    const Real coastOmegaDamping = 1.0F / (1.0F + 0.5F * kSmallTimeStep);
    REQUIRE(Near(body->linearVelocity.x, expectedDampedSpeed * coastDamping, kVelocityTolerance));
    REQUIRE(
        Near(body->angularVelocity, expectedDampedOmega * coastOmegaDamping, kVelocityTolerance));

    REQUIRE(world.ApplyLinearImpulse(added.id, Vec2{mass, 0.0F}));
    body = world.GetBody(added.id);
    REQUIRE(Near(body->linearVelocity.x, expectedDampedSpeed * coastDamping + 1.0F,
                 kVelocityTolerance));

    REQUIRE(world.ApplyAngularImpulse(added.id, inertia));
    body = world.GetBody(added.id);
    REQUIRE(Near(body->angularVelocity, expectedDampedOmega * coastOmegaDamping + 1.0F,
                 kVelocityTolerance));

    // Offset impulse at the center of mass changes only linear velocity.
    body = world.GetBody(added.id);
    const Vec2 com =
        body->transform.Translation() + body->transform.Rotation() * body->centerOfMass;
    const Real omegaBefore = body->angularVelocity;
    REQUIRE(world.ApplyImpulseAtPoint(added.id, Vec2{0.0F, mass}, com));
    body = world.GetBody(added.id);
    REQUIRE(Near(body->angularVelocity, omegaBefore, kVelocityTolerance));

    // Offset impulse produces torque r x J.
    const Real omegaBeforeOffset = body->angularVelocity;
    const Vec2 lever{1.0F, 0.0F};
    const Vec2 impulse{0.0F, mass};
    REQUIRE(world.ApplyImpulseAtPoint(added.id, impulse, com + lever));
    body = world.GetBody(added.id);
    const Real expectedDeltaOmega = vectors::Cross(lever, impulse) / inertia;
    REQUIRE(
        Near(body->angularVelocity, omegaBeforeOffset + expectedDeltaOmega, kVelocityTolerance));
}

TEST_CASE("static and kinematic bodies obey their force and transport rules", "[dynamics][world]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));

    const auto ground = world.AddBody(StaticBox(Vec2{0.0F, 0.0F}));
    REQUIRE(ground.Ok());
    REQUIRE_FALSE(world.ApplyForce(ground.id, Vec2{1.0F, 0.0F}));
    REQUIRE_FALSE(world.ApplyTorque(ground.id, 1.0F));
    REQUIRE_FALSE(world.ApplyLinearImpulse(ground.id, Vec2{1.0F, 0.0F}));
    REQUIRE_FALSE(world.ApplyAngularImpulse(ground.id, 1.0F));
    REQUIRE_FALSE(world.ApplyImpulseAtPoint(ground.id, Vec2{1.0F, 0.0F}, Vec2{0.0F, 0.0F}));
    REQUIRE_FALSE(world.SetLinearVelocity(ground.id, Vec2{1.0F, 0.0F}));
    REQUIRE_FALSE(world.SetAngularVelocity(ground.id, 1.0F));

    BodyDef kinematicDef{};
    kinematicDef.type = BodyType::Kinematic;
    kinematicDef.shape = BoxShape(0.5F, 0.25F);
    kinematicDef.transform = Transform2{Rot2{}, Vec2{0.0F, 1.0F}};
    kinematicDef.linearVelocity = Vec2{2.0F, 3.0F};
    kinematicDef.angularVelocity = 1.25F;
    kinematicDef.density = 1.0F;
    const auto kinematic = world.AddBody(kinematicDef);
    REQUIRE(kinematic.Ok());
    REQUIRE_FALSE(world.ApplyForce(kinematic.id, Vec2{10.0F, 10.0F}));
    REQUIRE_FALSE(world.ApplyTorque(kinematic.id, 10.0F));
    REQUIRE_FALSE(world.ApplyLinearImpulse(kinematic.id, Vec2{10.0F, 10.0F}));
    REQUIRE_FALSE(world.ApplyAngularImpulse(kinematic.id, 10.0F));

    const int steps = 10;
    for (int i = 0; i < steps; ++i) {
        REQUIRE(world.Step(kSmallTimeStep));
    }
    const Body* body = world.GetBody(kinematic.id);
    REQUIRE(body != nullptr);
    const Real t = kSmallTimeStep * static_cast<Real>(steps);
    REQUIRE(Near(body->transform.Translation().x, 2.0F * t, kAnalyticTolerance));
    REQUIRE(Near(body->transform.Translation().y, 1.0F + 3.0F * t, kAnalyticTolerance));
    REQUIRE(Near(body->transform.Rotation().Angle(), 1.25F * t, kAnalyticTolerance));
    REQUIRE(Near(body->linearVelocity.x, 2.0F, kAnalyticTolerance));
    REQUIRE(Near(body->linearVelocity.y, 3.0F, kAnalyticTolerance));

    const Body* groundBody = world.GetBody(ground.id);
    REQUIRE(groundBody != nullptr);
    REQUIRE(Near(groundBody->transform.Translation().x, 0.0F, kAnalyticTolerance));
    REQUIRE(Near(groundBody->transform.Translation().y, 0.0F, kAnalyticTolerance));
}

TEST_CASE("stats counters reflect broadphase, narrowphase and solver work", "[dynamics][world]") {
    SECTION("empty world performs no solver work") {
        World world;
        REQUIRE(world.Step(kSmallTimeStep));
        const WorldStats stats = world.Stats();
        REQUIRE(stats.bodyCount == 0U);
        REQUIRE(stats.awakeBodies == 0U);
        REQUIRE(stats.sleepingBodies == 0U);
        REQUIRE(stats.broadphasePairs == 0U);
        REQUIRE(stats.narrowphasePairs == 0U);
        REQUIRE(stats.contactConstraints == 0U);
        REQUIRE(stats.solvedContactConstraints == 0U);
        REQUIRE(stats.solverIterations == 0U);
    }

    SECTION("static-static pairs are filtered before narrowphase") {
        World world;
        (void)world.AddBody(StaticBox(Vec2{0.0F, 0.0F}, 2.0F, 2.0F));
        (void)world.AddBody(StaticBox(Vec2{0.5F, 0.0F}, 1.0F, 1.0F));
        REQUIRE(world.Step(kSmallTimeStep));
        const WorldStats stats = world.Stats();
        REQUIRE(stats.bodyCount == 2U);
        REQUIRE(stats.awakeBodies == 0U);
        REQUIRE(stats.sleepingBodies == 0U);
        REQUIRE(stats.broadphasePairs == 1U);
        REQUIRE(stats.narrowphasePairs == 0U);
        REQUIRE(stats.contactConstraints == 0U);
        REQUIRE(stats.solvedContactConstraints == 0U);
        REQUIRE(stats.solverIterations == 0U);
    }

    SECTION("contact pairs are counted and solved") {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        const auto ground = world.AddBody(StaticBox(Vec2{0.0F, 0.0F}, 5.0F, 0.5F));
        REQUIRE(ground.Ok());
        BodyDef falling = DynamicCircle(Vec2{0.0F, 1.0F}, 0.5F);
        const auto body = world.AddBody(falling);
        REQUIRE(body.Ok());

        // The circle starts touching the ground top at y = 0.5; touching
        // contacts are evaluated and solved without requiring penetration.
        REQUIRE(world.Step(kSmallTimeStep));
        const WorldStats stats = world.Stats();
        REQUIRE(stats.bodyCount == 2U);
        REQUIRE(stats.awakeBodies == 1U);
        REQUIRE(stats.broadphasePairs >= 1U);
        REQUIRE(stats.narrowphasePairs >= 1U);
        REQUIRE(stats.contactConstraints >= 1U);
        REQUIRE(stats.solvedContactConstraints == stats.contactConstraints);
        REQUIRE(stats.solverIterations > 0U);
    }
}
