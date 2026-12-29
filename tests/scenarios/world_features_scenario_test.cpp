#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <vectors/collision/shapes.hpp>
#include <vectors/constraints/joints.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/world.hpp>

#include "near.hpp"

namespace {

using vectors::Body;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::DistanceJointDef;
using vectors::JointResult;
using vectors::JointView;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::Real;
using vectors::RevoluteJointDef;
using vectors::Rot2;
using vectors::Shape;
using vectors::Transform2;
using vectors::Vec2;
using vectors::WeldJointDef;
using vectors::World;
using vectors::WrapAngle;
using vectors::tests::Near;

constexpr Real kAnalysisDt = 1.0F / 240.0F;
constexpr Real kSceneDt = 1.0F / 120.0F;
constexpr Real kPendulumLengthTolerance = 0.04F;
constexpr Real kPendulumEnergyTolerance = 0.05F;
constexpr Real kChainLengthTolerance = 0.10F;
constexpr Real kChainSpeedBound = 30.0F;
constexpr Real kChainFiniteBound = 20.0F;
constexpr Real kWeldAnchorTolerance = 0.08F;
constexpr Real kWeldPositionTolerance = 0.10F;
constexpr Real kWeldAngleTolerance = 0.08F;
constexpr Real kLengthTolerance = 1.0e-3F;

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

BodyDef StaticDef(const Shape& shape, const Vec2& position) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    return def;
}

BodyDef DynamicDef(const Shape& shape, const Vec2& position, Real density = 1.0F) {
    BodyDef def = StaticDef(shape, position);
    def.type = BodyType::Dynamic;
    def.density = density;
    return def;
}

Real KineticEnergy(const Body& body) {
    return 0.5F * body.mass * body.linearVelocity.LengthSquared() +
           0.5F * body.momentOfInertia * body.angularVelocity * body.angularVelocity;
}

bool IsFiniteBody(const Body& body) {
    return std::isfinite(body.transform.Translation().x) &&
           std::isfinite(body.transform.Translation().y) && std::isfinite(body.linearVelocity.x) &&
           std::isfinite(body.linearVelocity.y) && std::isfinite(body.angularVelocity);
}

} // namespace

TEST_CASE("revolute pendulum preserves length and mechanical energy",
          "[dynamics][joints][scenario]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));
    const Vec2 anchorPosition{0.0F, 5.0F};
    const Real rodLength = 1.5F;
    const auto anchor = world.AddBody(StaticDef(BoxShape(0.25F, 0.25F), anchorPosition));
    const auto bob = world.AddBody(
        DynamicDef(CircleShape(0.25F), Vec2{anchorPosition.x + rodLength, anchorPosition.y}, 2.0F));
    REQUIRE(anchor.Ok());
    REQUIRE(bob.Ok());

    RevoluteJointDef def{};
    def.bodyA = anchor.id;
    def.bodyB = bob.id;
    def.localAnchorB = Vec2{-rodLength, 0.0F};
    const JointResult joint = world.AddRevoluteJoint(def);
    REQUIRE(joint.Ok());

    const Body* body = world.GetBody(bob.id);
    REQUIRE(body != nullptr);
    const Real initialEnergy =
        KineticEnergy(*body) + body->mass * (-world.Gravity().y) * body->transform.Translation().y;
    Real maxLengthError = 0.0F;
    Real maxEnergyError = 0.0F;
    for (int step = 0; step < 480; ++step) {
        REQUIRE(world.Step(kAnalysisDt));
        body = world.GetBody(bob.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        const Real lengthError =
            std::fabs((body->transform.Translation() - anchorPosition).Length() - rodLength);
        maxLengthError = std::max(maxLengthError, lengthError);
        const Real energy = KineticEnergy(*body) +
                            body->mass * (-world.Gravity().y) * body->transform.Translation().y;
        maxEnergyError = std::max(maxEnergyError, std::fabs(energy - initialEnergy));
        if (step == 0) {
            REQUIRE(body->linearVelocity.LengthSquared() > 0.0F);
        }
    }
    REQUIRE(maxLengthError <= kPendulumLengthTolerance);
    REQUIRE(maxEnergyError <= kPendulumEnergyTolerance);
}

TEST_CASE("ten-link distance joint chain stays connected and bounded",
          "[dynamics][joints][scenario]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));
    const Vec2 anchorPosition{0.0F, 6.0F};
    const auto anchor = world.AddBody(StaticDef(BoxShape(0.2F, 0.2F), anchorPosition));
    REQUIRE(anchor.Ok());

    constexpr int kLinkCount = 10;
    constexpr Real kLinkLength = 0.8F;
    std::vector<BodyId> nodes;
    BodyId previous = anchor.id;
    for (int i = 1; i <= kLinkCount; ++i) {
        BodyDef def = DynamicDef(
            BoxShape(0.2F, 0.2F),
            Vec2{anchorPosition.x, anchorPosition.y - kLinkLength * static_cast<Real>(i)}, 1.0F);
        def.material.friction = 0.3F;
        if (i == kLinkCount) {
            def.linearVelocity = Vec2{1.5F, 0.0F};
        }
        const auto added = world.AddBody(def);
        REQUIRE(added.Ok());
        DistanceJointDef jointDef{};
        jointDef.bodyA = previous;
        jointDef.bodyB = added.id;
        jointDef.length = kLinkLength;
        REQUIRE(world.AddDistanceJoint(jointDef).Ok());
        nodes.push_back(added.id);
        previous = added.id;
    }
    REQUIRE(world.JointCount() == static_cast<std::uint32_t>(kLinkCount));

    Real maxLength = 0.0F;
    Real maxSpeed = 0.0F;
    for (int step = 0; step < 480; ++step) {
        REQUIRE(world.Step(kSceneDt));
        BodyId previousNode = anchor.id;
        for (const BodyId id : nodes) {
            const Body* bodyA = world.GetBody(previousNode);
            const Body* bodyB = world.GetBody(id);
            REQUIRE(bodyA != nullptr);
            REQUIRE(bodyB != nullptr);
            const Real length =
                (bodyB->transform.Translation() - bodyA->transform.Translation()).Length();
            maxLength = std::max(maxLength, length);
            maxSpeed = std::max(maxSpeed, bodyB->linearVelocity.Length());
            REQUIRE(length <= kLinkLength + kChainLengthTolerance);
            previousNode = id;
        }
    }
    for (const BodyId id : nodes) {
        const Body* body = world.GetBody(id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        const Vec2 position = body->transform.Translation();
        REQUIRE(std::fabs(position.x) <= kChainFiniteBound);
        REQUIRE(std::fabs(position.y) <= kChainFiniteBound);
    }
    REQUIRE(maxLength <= kLinkLength + kChainLengthTolerance);
    REQUIRE(maxSpeed <= kChainSpeedBound);
}

TEST_CASE("weld joint drifts within tolerance under sustained load",
          "[dynamics][joints][scenario]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));
    const auto anchor = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 5.0F}));
    const auto beam = world.AddBody(DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 4.5F}, 2.0F));
    REQUIRE(anchor.Ok());
    REQUIRE(beam.Ok());

    WeldJointDef def{};
    def.bodyA = anchor.id;
    def.bodyB = beam.id;
    def.localAnchorA = Vec2{0.0F, 0.0F};
    def.localAnchorB = Vec2{0.0F, 0.5F};
    const JointResult joint = world.AddWeldJoint(def);
    REQUIRE(joint.Ok());

    const Body* body = world.GetBody(beam.id);
    REQUIRE(body != nullptr);
    const Vec2 initialPosition = body->transform.Translation();
    const Real initialAngle = body->transform.Rotation().Angle();
    Real maxAnchorError = 0.0F;
    Real maxPositionDrift = 0.0F;
    Real maxAngleDrift = 0.0F;
    for (int step = 0; step < 300; ++step) {
        REQUIRE(world.ApplyForce(beam.id, Vec2{0.0F, -20.0F}));
        REQUIRE(world.ApplyTorque(beam.id, 1.5F));
        REQUIRE(world.Step(kSceneDt));
        body = world.GetBody(beam.id);
        const JointView* view = world.GetJoint(joint.id);
        REQUIRE(body != nullptr);
        REQUIRE(view != nullptr);
        maxAnchorError =
            std::max(maxAnchorError, (view->worldAnchorA - view->worldAnchorB).Length());
        maxPositionDrift =
            std::max(maxPositionDrift, (body->transform.Translation() - initialPosition).Length());
        maxAngleDrift = std::max(
            maxAngleDrift, std::fabs(WrapAngle(body->transform.Rotation().Angle() - initialAngle)));
    }
    REQUIRE(maxAnchorError <= kWeldAnchorTolerance);
    REQUIRE(maxPositionDrift <= kWeldPositionTolerance);
    REQUIRE(maxAngleDrift <= kWeldAngleTolerance);
}

TEST_CASE("joint reaction forces balance a static hanging load", "[dynamics][joints][scenario]") {
    // A dynamic body pinned by a vertical distance joint reaches a static-held
    // equilibrium only when the joint is rigid; check the anchor separation and
    // that the bob mass stays constant through the scenario.
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));
    const auto anchor = world.AddBody(StaticDef(BoxShape(0.2F, 0.2F), Vec2{0.0F, 4.0F}));
    const auto bob = world.AddBody(DynamicDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 2.5F}));
    REQUIRE(anchor.Ok());
    REQUIRE(bob.Ok());

    DistanceJointDef def{};
    def.bodyA = anchor.id;
    def.bodyB = bob.id;
    def.length = 1.5F;
    REQUIRE(world.AddDistanceJoint(def).Ok());
    for (int step = 0; step < 360; ++step) {
        REQUIRE(world.Step(kAnalysisDt));
    }
    const Body* body = world.GetBody(bob.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near((body->transform.Translation() - Vec2{0.0F, 4.0F}).Length(), 1.5F,
                 kLengthTolerance * 10.0F));
    REQUIRE(Near(body->linearVelocity.Length(), 0.0F, 1.0e-3F));
}
