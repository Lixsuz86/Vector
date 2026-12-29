#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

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
using vectors::ContactEvent;
using vectors::ContactEventType;
using vectors::DistanceJointDef;
using vectors::JointId;
using vectors::JointResult;
using vectors::kPi;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::PrismaticJointDef;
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
constexpr Real kFrameDt = 1.0F / 60.0F;
constexpr Real kAngleTolerance = 0.08F;
constexpr Real kOvershootTolerance = 0.12F;
constexpr Real kPositionTolerance = 0.06F;
constexpr Real kPositionOvershoot = 0.10F;
constexpr Real kMotorSpeedTolerance = 0.12F;
constexpr Real kVelocityTolerance = 1.0e-3F;

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

BodyDef StaticDef(const Shape& shape, const Vec2& position, Real angle = 0.0F) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2::FromAngle(angle), position};
    def.density = 1.0F;
    return def;
}

BodyDef DynamicDef(const Shape& shape, const Vec2& position, Real angle = 0.0F) {
    BodyDef def = StaticDef(shape, position, angle);
    def.type = BodyType::Dynamic;
    return def;
}

Real RelativeAngle(const Body& bodyA, const Body& bodyB) {
    return (bodyB.transform.Rotation() * bodyA.transform.Rotation().Inverse()).Angle();
}

bool HasEvent(const World& world, ContactEventType type, BodyId bodyA, BodyId bodyB) {
    for (const ContactEvent& event : world.ContactEvents()) {
        if (event.type == type && event.bodyA == bodyA && event.bodyB == bodyB) {
            return true;
        }
    }
    return false;
}

} // namespace

TEST_CASE("revolute joint limit stops at the bound and motor reaches target speed",
          "[dynamics][joints][solver]") {
    {
        World world;
        REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto arm = world.AddBody(DynamicDef(BoxShape(1.0F, 0.2F), Vec2{0.0F, 0.0F}));
        REQUIRE(base.Ok());
        REQUIRE(arm.Ok());

        RevoluteJointDef def{};
        def.bodyA = base.id;
        def.bodyB = arm.id;
        def.enableLimit = true;
        def.lowerAngle = -0.5F;
        def.upperAngle = 0.5F;
        def.enableMotor = true;
        def.motorSpeed = 2.0F;
        def.maxMotorTorque = 50.0F;
        const JointResult joint = world.AddRevoluteJoint(def);
        REQUIRE(joint.Ok());

        Real maxAngle = -100.0F;
        for (int step = 0; step < 480; ++step) {
            REQUIRE(world.Step(kAnalysisDt));
            const Body* baseBody = world.GetBody(base.id);
            const Body* armBody = world.GetBody(arm.id);
            REQUIRE(baseBody != nullptr);
            REQUIRE(armBody != nullptr);
            const Real angle = RelativeAngle(*baseBody, *armBody);
            maxAngle = std::max(maxAngle, angle);
        }
        const Body* baseBody = world.GetBody(base.id);
        const Body* armBody = world.GetBody(arm.id);
        REQUIRE(baseBody != nullptr);
        REQUIRE(armBody != nullptr);
        const Real finalAngle = RelativeAngle(*baseBody, *armBody);
        REQUIRE(finalAngle <= def.upperAngle + kAngleTolerance);
        REQUIRE(finalAngle >= def.upperAngle - kAngleTolerance);
        REQUIRE(maxAngle <= def.upperAngle + kOvershootTolerance);
    }

    {
        World world;
        REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto arm = world.AddBody(DynamicDef(BoxShape(1.0F, 0.2F), Vec2{0.0F, 0.0F}));
        REQUIRE(base.Ok());
        REQUIRE(arm.Ok());

        RevoluteJointDef def{};
        def.bodyA = base.id;
        def.bodyB = arm.id;
        def.enableMotor = true;
        def.motorSpeed = 3.0F;
        def.maxMotorTorque = 50.0F;
        const JointResult joint = world.AddRevoluteJoint(def);
        REQUIRE(joint.Ok());
        for (int step = 0; step < 240; ++step) {
            REQUIRE(world.Step(kAnalysisDt));
        }
        const Body* baseBody = world.GetBody(base.id);
        const Body* armBody = world.GetBody(arm.id);
        REQUIRE(baseBody != nullptr);
        REQUIRE(armBody != nullptr);
        REQUIRE(Near(armBody->angularVelocity, def.motorSpeed, kMotorSpeedTolerance));
        REQUIRE(RelativeAngle(*baseBody, *armBody) > 0.5F);
    }
}

TEST_CASE("prismatic joint limits translation and motor follows the rotated axis",
          "[dynamics][joints][solver]") {
    {
        World world;
        REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto slider = world.AddBody(DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 0.0F}));
        REQUIRE(base.Ok());
        REQUIRE(slider.Ok());

        PrismaticJointDef def{};
        def.bodyA = base.id;
        def.bodyB = slider.id;
        def.localAxisA = Vec2{1.0F, 0.0F};
        def.enableLimit = true;
        def.lowerTranslation = -0.5F;
        def.upperTranslation = 1.0F;
        def.enableMotor = true;
        def.motorSpeed = 2.0F;
        def.maxMotorForce = 100.0F;
        const JointResult joint = world.AddPrismaticJoint(def);
        REQUIRE(joint.Ok());

        Real maxTranslation = -100.0F;
        for (int step = 0; step < 480; ++step) {
            REQUIRE(world.Step(kAnalysisDt));
            const Body* body = world.GetBody(slider.id);
            REQUIRE(body != nullptr);
            maxTranslation = std::max(maxTranslation, body->transform.Translation().x);
        }
        const Body* body = world.GetBody(slider.id);
        REQUIRE(body != nullptr);
        REQUIRE(body->transform.Translation().x <= def.upperTranslation + kPositionTolerance);
        REQUIRE(body->transform.Translation().x >= def.upperTranslation - kPositionTolerance);
        REQUIRE(maxTranslation <= def.upperTranslation + kPositionOvershoot);
        REQUIRE(Near(body->transform.Translation().y, 0.0F, kPositionTolerance));
        REQUIRE(Near(WrapAngle(body->transform.Rotation().Angle()), 0.0F, kAngleTolerance));
        REQUIRE(world.GetJoint(joint.id) != nullptr);
    }

    {
        World world;
        REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
        // Body A is rotated 90 degrees, so its local +X axis points along world +Y.
        const auto base =
            world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}, 0.5F * kPi));
        const BodyDef sliderDef = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 0.0F}, 0.5F * kPi);
        const auto slider = world.AddBody(sliderDef);
        REQUIRE(base.Ok());
        REQUIRE(slider.Ok());

        PrismaticJointDef def{};
        def.bodyA = base.id;
        def.bodyB = slider.id;
        def.localAxisA = Vec2{1.0F, 0.0F};
        def.enableMotor = true;
        def.motorSpeed = 2.0F;
        def.maxMotorForce = 100.0F;
        REQUIRE(world.AddPrismaticJoint(def).Ok());
        for (int step = 0; step < 240; ++step) {
            REQUIRE(world.Step(kAnalysisDt));
        }
        const Body* body = world.GetBody(slider.id);
        REQUIRE(body != nullptr);
        REQUIRE(Near(body->linearVelocity.x, 0.0F, kMotorSpeedTolerance));
        REQUIRE(Near(body->linearVelocity.y, def.motorSpeed, kMotorSpeedTolerance));
        REQUIRE(Near(body->transform.Translation().x, 0.0F, kPositionTolerance));
        REQUIRE(body->transform.Translation().y > 0.5F);
        REQUIRE(Near(body->angularVelocity, 0.0F, kMotorSpeedTolerance));
    }
}

TEST_CASE("collideConnected controls endpoint collision processing and events",
          "[dynamics][joints][filter]") {
    struct Case {
        bool collideConnected = false;
        std::size_t expectedContacts = 0U;
        std::uint32_t expectedNarrowphasePairs = 0U;
        bool expectBegin = false;
    };
    const Case cases[] = {
        {false, 0U, 0U, false},
        {true, 1U, 1U, true},
    };
    for (const Case& testCase : cases) {
        World world;
        REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
        const auto fixed = world.AddBody(StaticDef(BoxShape(1.0F, 1.0F), Vec2{0.0F, 0.0F}));
        const auto moving = world.AddBody(DynamicDef(CircleShape(0.25F), Vec2{1.1F, 0.0F}));
        REQUIRE(fixed.Ok());
        REQUIRE(moving.Ok());

        DistanceJointDef jointDef{};
        jointDef.bodyA = fixed.id;
        jointDef.bodyB = moving.id;
        jointDef.localAnchorA = Vec2{0.0F, 0.0F};
        jointDef.localAnchorB = Vec2{0.0F, 0.0F};
        jointDef.length = 1.1F;
        jointDef.collideConnected = testCase.collideConnected;
        REQUIRE(world.AddDistanceJoint(jointDef).Ok());

        REQUIRE(world.Step(kFrameDt));
        REQUIRE(world.Contacts().size() == testCase.expectedContacts);
        REQUIRE(world.Stats().narrowphasePairs == testCase.expectedNarrowphasePairs);
        if (testCase.expectBegin) {
            REQUIRE(HasEvent(world, ContactEventType::Begin, fixed.id, moving.id));
        } else {
            REQUIRE(world.ContactEvents().empty());
        }
        const JointId jointId = world.Joints()[0].id;
        REQUIRE(world.RemoveJoint(jointId));
        REQUIRE_FALSE(world.ContainsJoint(jointId));
    }
}

TEST_CASE("removing a joint enables endpoint collision", "[dynamics][joints][filter]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto fixed = world.AddBody(StaticDef(BoxShape(1.0F, 1.0F), Vec2{0.0F, 0.0F}));
    const auto moving = world.AddBody(DynamicDef(CircleShape(0.25F), Vec2{1.1F, 0.0F}));
    REQUIRE(fixed.Ok());
    REQUIRE(moving.Ok());

    DistanceJointDef jointDef{};
    jointDef.bodyA = fixed.id;
    jointDef.bodyB = moving.id;
    jointDef.length = 1.1F;
    jointDef.collideConnected = false;
    const JointResult joint = world.AddDistanceJoint(jointDef);
    REQUIRE(joint.Ok());
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().empty());
    REQUIRE(world.Stats().narrowphasePairs == 0U);

    REQUIRE(world.RemoveJoint(joint.id));
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().size() == 1U);
    REQUIRE(HasEvent(world, ContactEventType::Begin, fixed.id, moving.id));
}

TEST_CASE("removing a joint wakes both dynamic endpoints", "[dynamics][joints][sleep]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto first = world.AddBody(DynamicDef(CircleShape(0.25F), Vec2{0.0F, 0.0F}));
    const auto second = world.AddBody(DynamicDef(CircleShape(0.25F), Vec2{1.0F, 0.0F}));
    REQUIRE(first.Ok());
    REQUIRE(second.Ok());

    DistanceJointDef def{};
    def.bodyA = first.id;
    def.bodyB = second.id;
    def.length = 1.0F;
    const JointResult joint = world.AddDistanceJoint(def);
    REQUIRE(joint.Ok());
    REQUIRE(world.SetBodyAwake(first.id, false));
    REQUIRE(world.SetBodyAwake(second.id, false));
    REQUIRE(world.RemoveJoint(joint.id));
    const Body* firstBody = world.GetBody(first.id);
    const Body* secondBody = world.GetBody(second.id);
    REQUIRE(firstBody != nullptr);
    REQUIRE(secondBody != nullptr);
    REQUIRE(firstBody->awake);
    REQUIRE(secondBody->awake);
}

TEST_CASE("weld joint global and local anchors stay together under gravity",
          "[dynamics][joints][solver]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));
    const auto anchor = world.AddBody(StaticDef(BoxShape(0.25F, 0.25F), Vec2{0.0F, 5.0F}));
    const auto beam = world.AddBody(DynamicDef(BoxShape(0.5F, 0.25F), Vec2{0.5F, 5.0F}));
    REQUIRE(anchor.Ok());
    REQUIRE(beam.Ok());

    WeldJointDef def{};
    def.bodyA = anchor.id;
    def.bodyB = beam.id;
    def.localAnchorA = Vec2{0.25F, 0.0F};
    def.localAnchorB = Vec2{-0.25F, 0.0F};
    const JointResult joint = world.AddWeldJoint(def);
    REQUIRE(joint.Ok());
    for (int step = 0; step < 240; ++step) {
        REQUIRE(world.Step(kAnalysisDt));
    }
    const Body* anchorBody = world.GetBody(anchor.id);
    const Body* beamBody = world.GetBody(beam.id);
    const auto* view = world.GetJoint(joint.id);
    REQUIRE(anchorBody != nullptr);
    REQUIRE(beamBody != nullptr);
    REQUIRE(view != nullptr);
    REQUIRE((view->worldAnchorA - view->worldAnchorB).Length() <= kPositionTolerance);
    REQUIRE(Near(RelativeAngle(*anchorBody, *beamBody), 0.0F, kAngleTolerance));
    REQUIRE(Near(beamBody->transform.Translation().y, 5.0F, kPositionOvershoot));
}

TEST_CASE("distance joint holds a free body at fixed length", "[dynamics][joints][solver]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
    const auto body = world.AddBody(DynamicDef(BoxShape(0.5F, 0.5F), Vec2{1.0F, 0.0F}));
    REQUIRE(base.Ok());
    REQUIRE(body.Ok());

    DistanceJointDef def{};
    def.bodyA = base.id;
    def.bodyB = body.id;
    def.length = 1.0F;
    REQUIRE(world.AddDistanceJoint(def).Ok());
    REQUIRE(world.SetLinearVelocity(body.id, Vec2{0.0F, 0.0F}));

    for (int step = 0; step < 120; ++step) {
        REQUIRE(world.Step(kAnalysisDt));
    }
    const Body* result = world.GetBody(body.id);
    REQUIRE(result != nullptr);
    REQUIRE(std::isfinite(result->transform.Translation().x));
    REQUIRE(std::isfinite(result->transform.Translation().y));
    REQUIRE(std::isfinite(result->linearVelocity.x));
    REQUIRE(std::isfinite(result->linearVelocity.y));
    REQUIRE(Near((result->transform.Translation() - Vec2{0.0F, 0.0F}).Length(), 1.0F,
                 kPositionTolerance));
    REQUIRE(Near(result->linearVelocity.Length(), 0.0F, kVelocityTolerance));
}
