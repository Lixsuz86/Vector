#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include <vectors/collision/shapes.hpp>
#include <vectors/constraints/joints.hpp>
#include <vectors/core/ids.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/world.hpp>

#include "near.hpp"

namespace {

using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::DistanceJointDef;
using vectors::JointError;
using vectors::JointErrorName;
using vectors::JointId;
using vectors::JointResult;
using vectors::JointType;
using vectors::JointView;
using vectors::kMinDistanceJointLength;
using vectors::kMinJointAxisLength;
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
using vectors::tests::Near;

constexpr Real kViewTolerance = 1.0e-4F;

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

BodyDef DynamicDef(const Vec2& position) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = CircleShape(0.5F);
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    return def;
}

BodyDef StaticDef(const Vec2& position) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = MakeBox(0.5F, 0.5F).shape;
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    return def;
}

} // namespace

TEST_CASE("joint error names are non-empty", "[dynamics][joints]") {
    REQUIRE(std::strlen(JointErrorName(JointError::None)) > 0U);
    REQUIRE(std::strlen(JointErrorName(JointError::InvalidBody)) > 0U);
    REQUIRE(std::strlen(JointErrorName(JointError::SameBody)) > 0U);
    REQUIRE(std::strlen(JointErrorName(JointError::InvalidParameter)) > 0U);
    REQUIRE(std::strlen(JointErrorName(JointError::HandleExhausted)) > 0U);
}

TEST_CASE("joint creation validates bodies and definitions without mutating the world",
          "[dynamics][joints]") {
    World world;
    const auto staticBody = world.AddBody(StaticDef(Vec2{0.0F, 0.0F}));
    const auto dynamicBody = world.AddBody(DynamicDef(Vec2{2.0F, 0.0F}));
    REQUIRE(staticBody.Ok());
    REQUIRE(dynamicBody.Ok());

    DistanceJointDef distance{};
    distance.bodyA = staticBody.id;
    distance.bodyB = dynamicBody.id;
    distance.length = 2.0F;

    distance.bodyB = BodyId{};
    REQUIRE(world.AddDistanceJoint(distance).error == JointError::InvalidBody);
    distance.bodyB = staticBody.id;
    REQUIRE(world.AddDistanceJoint(distance).error == JointError::SameBody);
    distance.bodyB = dynamicBody.id;
    distance.length = kMinDistanceJointLength * 0.5F;
    REQUIRE(world.AddDistanceJoint(distance).error == JointError::InvalidParameter);
    distance.length = std::numeric_limits<Real>::quiet_NaN();
    REQUIRE(world.AddDistanceJoint(distance).error == JointError::InvalidParameter);
    distance.length = 2.0F;
    distance.localAnchorA = Vec2{std::numeric_limits<Real>::infinity(), 0.0F};
    REQUIRE(world.AddDistanceJoint(distance).error == JointError::InvalidParameter);
    REQUIRE(world.JointCount() == 0U);
    REQUIRE(world.Joints().empty());

    RevoluteJointDef revolute{};
    revolute.bodyA = staticBody.id;
    revolute.bodyB = dynamicBody.id;
    revolute.enableLimit = true;
    revolute.lowerAngle = 1.0F;
    revolute.upperAngle = 0.5F;
    REQUIRE(world.AddRevoluteJoint(revolute).error == JointError::InvalidParameter);
    revolute.lowerAngle = -0.5F;
    revolute.upperAngle = 0.5F;
    revolute.enableMotor = true;
    revolute.maxMotorTorque = -1.0F;
    REQUIRE(world.AddRevoluteJoint(revolute).error == JointError::InvalidParameter);
    revolute.maxMotorTorque = 10.0F;
    revolute.motorSpeed = std::numeric_limits<Real>::quiet_NaN();
    REQUIRE(world.AddRevoluteJoint(revolute).error == JointError::InvalidParameter);
    revolute.motorSpeed = 1.0F;
    revolute.localAnchorB = Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F};
    REQUIRE(world.AddRevoluteJoint(revolute).error == JointError::InvalidParameter);
    REQUIRE(world.JointCount() == 0U);

    PrismaticJointDef prismatic{};
    prismatic.bodyA = staticBody.id;
    prismatic.bodyB = dynamicBody.id;
    prismatic.localAxisA = Vec2{0.0F, 0.0F};
    REQUIRE(world.AddPrismaticJoint(prismatic).error == JointError::InvalidParameter);
    prismatic.localAxisA = Vec2{kMinJointAxisLength * 0.5F, 0.0F};
    REQUIRE(world.AddPrismaticJoint(prismatic).error == JointError::InvalidParameter);
    prismatic.localAxisA = Vec2{1.0F, 0.0F};
    prismatic.enableLimit = true;
    prismatic.lowerTranslation = 1.0F;
    prismatic.upperTranslation = 1.0F - kMinDistanceJointLength;
    REQUIRE(world.AddPrismaticJoint(prismatic).error == JointError::InvalidParameter);
    prismatic.lowerTranslation = 0.0F;
    prismatic.upperTranslation = 1.0F;
    prismatic.enableMotor = true;
    prismatic.maxMotorForce = -0.5F;
    REQUIRE(world.AddPrismaticJoint(prismatic).error == JointError::InvalidParameter);
    REQUIRE(world.JointCount() == 0U);

    WeldJointDef weld{};
    weld.bodyA = staticBody.id;
    weld.bodyB = dynamicBody.id;
    weld.localAnchorA = Vec2{0.0F, 0.0F};
    weld.localAnchorB = Vec2{0.0F, 0.0F};
    const JointResult validWeld = world.AddWeldJoint(weld);
    REQUIRE(validWeld.Ok());
    REQUIRE(world.JointCount() == 1U);

    weld.bodyA = BodyId{};
    REQUIRE(world.AddWeldJoint(weld).error == JointError::InvalidBody);
    weld.bodyA = staticBody.id;
    weld.localAnchorA = Vec2{0.0F, std::numeric_limits<Real>::quiet_NaN()};
    REQUIRE(world.AddWeldJoint(weld).error == JointError::InvalidParameter);
    REQUIRE(world.JointCount() == 1U);
}

TEST_CASE("joint views reflect world anchors and live joints in slot order", "[dynamics][joints]") {
    World world;
    BodyDef staticDef = StaticDef(Vec2{0.0F, 0.0F});
    staticDef.transform = Transform2{Rot2::FromAngle(kPi * 0.5F), Vec2{0.0F, 0.0F}};
    const auto staticBody = world.AddBody(staticDef);

    BodyDef dynamicDef = DynamicDef(Vec2{1.0F, 1.0F});
    dynamicDef.transform = Transform2{Rot2::FromAngle(kPi * 0.5F), Vec2{1.0F, 1.0F}};
    const auto dynamicBody = world.AddBody(dynamicDef);
    REQUIRE(staticBody.Ok());
    REQUIRE(dynamicBody.Ok());

    WeldJointDef weld{};
    weld.bodyA = staticBody.id;
    weld.bodyB = dynamicBody.id;
    weld.localAnchorA = Vec2{1.0F, 0.0F};
    weld.localAnchorB = Vec2{1.0F, 0.0F};
    weld.collideConnected = true;
    const JointResult weldResult = world.AddWeldJoint(weld);
    REQUIRE(weldResult.Ok());

    DistanceJointDef distance{};
    distance.bodyA = staticBody.id;
    distance.bodyB = dynamicBody.id;
    distance.localAnchorA = Vec2{0.0F, 0.0F};
    distance.localAnchorB = Vec2{0.0F, 0.0F};
    distance.length = 2.0F;
    const JointResult distanceResult = world.AddDistanceJoint(distance);
    REQUIRE(distanceResult.Ok());

    REQUIRE(world.JointCount() == 2U);
    REQUIRE(world.ContainsJoint(weldResult.id));
    REQUIRE(world.ContainsJoint(distanceResult.id));

    const JointView* welView = world.GetJoint(weldResult.id);
    REQUIRE(welView != nullptr);
    REQUIRE(welView->id == weldResult.id);
    REQUIRE(welView->type == JointType::Weld);
    REQUIRE(welView->bodyA == staticBody.id);
    REQUIRE(welView->bodyB == dynamicBody.id);
    REQUIRE(welView->collideConnected);
    // Rot2(+pi/2) * (1, 0) = (0, 1).
    REQUIRE(Near(welView->worldAnchorA.x, 0.0F, kViewTolerance));
    REQUIRE(Near(welView->worldAnchorA.y, 1.0F, kViewTolerance));
    REQUIRE(Near(welView->worldAnchorB.x, 1.0F, kViewTolerance));
    REQUIRE(Near(welView->worldAnchorB.y, 2.0F, kViewTolerance));

    const JointView* distanceView = world.GetJoint(distanceResult.id);
    REQUIRE(distanceView != nullptr);
    REQUIRE(distanceView->type == JointType::Distance);
    REQUIRE_FALSE(distanceView->collideConnected);

    const auto views = world.Joints();
    REQUIRE(views.size() == 2U);
    REQUIRE(views[0].id == weldResult.id);
    REQUIRE(views[1].id == distanceResult.id);
    REQUIRE(world.GetJoint(JointId{}) == nullptr);

    REQUIRE(world.RemoveJoint(weldResult.id));
    REQUIRE_FALSE(world.RemoveJoint(weldResult.id));
    REQUIRE_FALSE(world.ContainsJoint(weldResult.id));
    REQUIRE(world.GetJoint(weldResult.id) == nullptr);
    REQUIRE(world.JointCount() == 1U);
    REQUIRE(world.Joints().size() == 1U);
    REQUIRE(world.Joints()[0].id == distanceResult.id);

    // Recycled joint slots reject stale handles.
    const JointResult recreated = world.AddWeldJoint(weld);
    REQUIRE(recreated.Ok());
    REQUIRE(recreated.id != weldResult.id);
    REQUIRE_FALSE(world.ContainsJoint(weldResult.id));
    REQUIRE(world.ContainsJoint(recreated.id));
    REQUIRE(world.JointCount() == 2U);
}

TEST_CASE("removing a body removes its joints and wakes connected dynamics", "[dynamics][joints]") {
    World world;
    const auto staticBody = world.AddBody(StaticDef(Vec2{0.0F, 0.0F}));
    const auto dynamicBody = world.AddBody(DynamicDef(Vec2{1.0F, 0.0F}));
    const auto otherBody = world.AddBody(DynamicDef(Vec2{2.0F, 0.0F}));
    REQUIRE(staticBody.Ok());
    REQUIRE(dynamicBody.Ok());
    REQUIRE(otherBody.Ok());

    DistanceJointDef def{};
    def.bodyA = staticBody.id;
    def.bodyB = dynamicBody.id;
    def.length = 1.0F;
    const JointResult joint = world.AddDistanceJoint(def);
    REQUIRE(joint.Ok());

    WeldJointDef weld{};
    weld.bodyA = dynamicBody.id;
    weld.bodyB = otherBody.id;
    const JointResult weldJoint = world.AddWeldJoint(weld);
    REQUIRE(weldJoint.Ok());
    REQUIRE(world.JointCount() == 2U);

    REQUIRE(world.SetBodyAwake(dynamicBody.id, false));
    REQUIRE(world.SetBodyAwake(otherBody.id, false));
    REQUIRE(world.RemoveBody(staticBody.id));
    REQUIRE(world.JointCount() == 1U);
    REQUIRE_FALSE(world.ContainsJoint(joint.id));
    REQUIRE(world.ContainsJoint(weldJoint.id));
    REQUIRE(world.GetBody(staticBody.id) == nullptr);

    const auto remaining = world.GetJoint(weldJoint.id);
    REQUIRE(remaining != nullptr);
    REQUIRE(remaining->bodyA == dynamicBody.id);
    REQUIRE(remaining->bodyB == otherBody.id);
}

TEST_CASE("joint creation wakes sleeping dynamic endpoints", "[dynamics][joints]") {
    World world;
    const auto staticBody = world.AddBody(StaticDef(Vec2{0.0F, 0.0F}));
    const auto dynamicA = world.AddBody(DynamicDef(Vec2{1.0F, 0.0F}));
    const auto dynamicB = world.AddBody(DynamicDef(Vec2{2.0F, 0.0F}));
    REQUIRE(staticBody.Ok());
    REQUIRE(dynamicA.Ok());
    REQUIRE(dynamicB.Ok());
    REQUIRE(world.SetBodyAwake(dynamicA.id, false));
    REQUIRE(world.SetBodyAwake(dynamicB.id, false));

    DistanceJointDef def{};
    def.bodyA = dynamicA.id;
    def.bodyB = dynamicB.id;
    def.localAnchorA = Vec2{0.0F, 0.0F};
    def.localAnchorB = Vec2{0.0F, 0.0F};
    def.length = 1.0F;
    REQUIRE(world.AddDistanceJoint(def).Ok());
    const auto* bodyA = world.GetBody(dynamicA.id);
    const auto* bodyB = world.GetBody(dynamicB.id);
    REQUIRE(bodyA != nullptr);
    REQUIRE(bodyB != nullptr);
    REQUIRE(bodyA->awake);
    REQUIRE(bodyB->awake);

    REQUIRE(world.SetBodyAwake(dynamicA.id, false));
    REQUIRE(world.SetBodyAwake(dynamicB.id, false));
    WeldJointDef weld{};
    weld.bodyA = staticBody.id;
    weld.bodyB = dynamicB.id;
    REQUIRE(world.AddWeldJoint(weld).Ok());
    bodyB = world.GetBody(dynamicB.id);
    REQUIRE(bodyB != nullptr);
    REQUIRE(bodyB->awake);
    const auto* stillAsleep = world.GetBody(dynamicA.id);
    REQUIRE(stillAsleep != nullptr);
    REQUIRE_FALSE(stillAsleep->awake);
}
