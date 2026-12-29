#include "check_harness.hpp"

#include "vectors/collision/collision_filter.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/constraints/joints.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/world/world.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using vectors::AABB2;
using vectors::Body;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::CollisionFilter;
using vectors::ContactEvent;
using vectors::ContactEventType;
using vectors::Cross;
using vectors::DistanceJointDef;
using vectors::Dot;
using vectors::IsNearlyEqual;
using vectors::JointError;
using vectors::JointId;
using vectors::JointResult;
using vectors::JointType;
using vectors::JointView;
using vectors::kDefaultGravity;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::kPositionTolerance;
using vectors::kTimeToSleep;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakePolygon;
using vectors::Material;
using vectors::PrismaticJointDef;
using vectors::RayCastHit;
using vectors::Real;
using vectors::RevoluteJointDef;
using vectors::Rot2;
using vectors::Shape;
using vectors::ShouldCollide;
using vectors::Transform2;
using vectors::Vec2;
using vectors::WeldJointDef;
using vectors::World;
using vectors::WorldStats;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;
using vectors::examples::Skip;

// Named tolerances and budgets for Phase 4 checks.
constexpr Real kAnalysisDt = 1.0F / 240.0F;
constexpr Real kSceneDt = 1.0F / 120.0F;
constexpr Real kFrameDt = 1.0F / 60.0F;
constexpr Real kPendulumLengthTolerance = 0.04F;
constexpr Real kPendulumEnergyTolerance = 0.05F;
constexpr Real kLimitAngleTolerance = 0.08F;
constexpr Real kLimitOvershootTolerance = 0.12F;
constexpr Real kMotorSpeedTolerance = 0.12F;
constexpr Real kLimitPositionTolerance = 0.06F;
constexpr Real kLimitPositionOvershoot = 0.10F;
constexpr Real kChainLengthTolerance = 0.10F;
constexpr Real kChainFiniteBound = 20.0F;
constexpr Real kWeldAnchorTolerance = 0.08F;
constexpr Real kWeldAngleTolerance = 0.08F;
constexpr Real kWeldPositionTolerance = 0.10F;
constexpr Real kSensorTrajectoryTolerance = 0.03F;
constexpr Real kSensorVelocityTolerance = 0.02F;
constexpr Real kRayDistanceTolerance = 1.0e-3F;
constexpr Real kRayNormalTolerance = 1.0e-3F;
constexpr Real kRayPointTolerance = 1.0e-3F;
constexpr Real kSleepSpeedTolerance = 1.0e-3F;
[[maybe_unused]] constexpr Real kSleepRatioBudget = 0.20F;
[[maybe_unused]] constexpr Real kActivePerfWarmupSteps = 60;
// Packed stacks can keep micro-jittering above the sleep speed threshold for
// many simulated seconds after impact; cap the deterministic settle window.
[[maybe_unused]] constexpr Real kSleepingPerfWarmupTime = 30.0F;

class Checker {
public:
    bool Near(std::string_view label, Real actual, Real expected, Real tolerance) {
        if (IsNearlyEqual(actual, expected, tolerance)) {
            return true;
        }
        FailWith(std::string(label) + ": expected " + std::to_string(expected) + ", got " +
                 std::to_string(actual));
        return false;
    }

    bool NearVec(std::string_view label, const Vec2& actual, const Vec2& expected, Real tolerance) {
        if (IsNearlyEqual(actual.x, expected.x, tolerance) &&
            IsNearlyEqual(actual.y, expected.y, tolerance)) {
            return true;
        }
        FailWith(std::string(label) + ": vector mismatch");
        return false;
    }

    bool True(std::string_view label, bool condition) {
        if (condition) {
            return true;
        }
        FailWith(std::string(label) + " evaluated false");
        return false;
    }

    [[nodiscard]] bool Ok() const noexcept {
        return failure_.empty();
    }

    [[nodiscard]] const std::string& Failure() const noexcept {
        return failure_;
    }

private:
    void FailWith(std::string message) {
        if (failure_.empty()) {
            failure_ = std::move(message);
        }
    }

    std::string failure_;
};

CheckResult ExpectChecker(const Checker& checker, std::string detail) {
    if (!checker.Ok()) {
        return Fail(checker.Failure());
    }
    return Pass(std::move(detail));
}

bool IsFiniteVec(const Vec2& value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

bool IsFiniteBody(const Body& body) {
    return IsFiniteVec(body.transform.Translation()) &&
           std::isfinite(body.transform.Rotation().Cos()) &&
           std::isfinite(body.transform.Rotation().Sin()) && IsFiniteVec(body.linearVelocity) &&
           std::isfinite(body.angularVelocity);
}

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

BodyDef DynamicDef(const Shape& shape, const Vec2& position, Real density = 1.0F) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.density = density;
    return def;
}

BodyDef StaticDef(const Shape& shape, const Vec2& position, Real rotation = 0.0F) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2::FromAngle(rotation), position};
    def.density = 1.0F;
    return def;
}

Real KineticEnergy(const Body& body) {
    return 0.5F * body.mass * body.linearVelocity.LengthSquared() +
           0.5F * body.momentOfInertia * body.angularVelocity * body.angularVelocity;
}

Real RelativeAngleToReference(const World& world, JointId id, Real referenceAngle) {
    const JointView* view = world.GetJoint(id);
    if (view == nullptr) {
        return std::numeric_limits<Real>::quiet_NaN();
    }
    const Body* bodyA = world.GetBody(view->bodyA);
    const Body* bodyB = world.GetBody(view->bodyB);
    if (bodyA == nullptr || bodyB == nullptr) {
        return std::numeric_limits<Real>::quiet_NaN();
    }
    const Real current =
        (bodyB->transform.Rotation() * bodyA->transform.Rotation().Inverse()).Angle();
    return vectors::WrapAngle(current - referenceAngle);
}

CheckResult RevolutePendulumEnergyAndLength(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});

    const Vec2 anchorPosition{0.0F, 2.0F};
    const Real rodLength = 2.0F;
    const BodyDef anchorDef = StaticDef(BoxShape(0.2F, 0.2F), anchorPosition);
    const auto anchor = world.AddBody(anchorDef);
    check.True("pendulum anchor added", anchor.Ok());

    const Real bobRadius = 0.25F;
    BodyDef bobDef = DynamicDef(CircleShape(bobRadius), Vec2{rodLength, anchorPosition.y}, 2.0F);
    const auto bob = world.AddBody(bobDef);
    check.True("pendulum bob added", bob.Ok());

    RevoluteJointDef jointDef{};
    jointDef.bodyA = anchor.id;
    jointDef.bodyB = bob.id;
    jointDef.localAnchorA = Vec2{0.0F, 0.0F};
    jointDef.localAnchorB = Vec2{-rodLength, 0.0F};
    const JointResult joint = world.AddRevoluteJoint(jointDef);
    check.True("revolute joint added", joint.Ok());
    check.True("joint count is one", world.JointCount() == 1U);
    check.True("joint contained", world.ContainsJoint(joint.id));
    const JointView* jointView = world.GetJoint(joint.id);
    check.True("joint view exists", jointView != nullptr);
    if (jointView != nullptr) {
        check.True("joint type revolute", jointView->type == JointType::Revolute);
        check.True("joint endpoint ids",
                   jointView->bodyA == anchor.id && jointView->bodyB == bob.id);
    }

    const Body* body = world.GetBody(bob.id);
    check.True("pendulum body exists", body != nullptr);
    if (body == nullptr) {
        return Fail(check.Failure());
    }
    const Real initialEnergy =
        KineticEnergy(*body) + body->mass * (-world.Gravity().y) * body->transform.Translation().y;
    Real maxEnergyError = 0.0F;
    Real maxLengthError = 0.0F;
    bool finite = true;
    for (int step = 0; step < 480; ++step) {
        if (!world.Step(kAnalysisDt)) {
            check.True("pendulum step succeeded", false);
            break;
        }
        body = world.GetBody(bob.id);
        if (body == nullptr || !IsFiniteBody(*body)) {
            finite = false;
            break;
        }
        const Vec2 fromAnchor = body->transform.Translation() - anchorPosition;
        const Real lengthError = std::fabs(fromAnchor.Length() - rodLength);
        if (lengthError > maxLengthError) {
            maxLengthError = lengthError;
        }
        const Real energy = KineticEnergy(*body) +
                            body->mass * (-world.Gravity().y) * body->transform.Translation().y;
        const Real energyError = std::fabs(energy - initialEnergy);
        if (energyError > maxEnergyError) {
            maxEnergyError = energyError;
        }
        if (step == 0) {
            check.True("pendulum moves under gravity", body->linearVelocity.LengthSquared() > 0.0F);
        }
    }
    check.True("pendulum remains finite", finite);
    check.True("pendulum length bounded (" + std::to_string(maxLengthError) + ")",
               maxLengthError <= kPendulumLengthTolerance);
    check.True("pendulum energy drift bounded (" + std::to_string(maxEnergyError) + ")",
               maxEnergyError <= kPendulumEnergyTolerance);
    return ExpectChecker(check, "revolute pendulum preserves rod length and mechanical energy");
}

CheckResult RevoluteLimitAndMotor(const CheckContext&) {
    Checker check;

    {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto arm = world.AddBody(DynamicDef(BoxShape(1.0F, 0.2F), Vec2{0.0F, 0.0F}));
        check.True("revolute limit bodies added", base.Ok() && arm.Ok());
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
        check.True("revolute limit joint added", joint.Ok());

        Real maxAngle = -100.0F;
        for (int i = 0; i < 480; ++i) {
            check.True("revolute limit step", world.Step(kAnalysisDt));
            const Real angle = RelativeAngleToReference(world, joint.id, 0.0F);
            if (angle > maxAngle) {
                maxAngle = angle;
            }
        }
        const Real finalAngle = RelativeAngleToReference(world, joint.id, 0.0F);
        check.True("revolute limit holds upper bound (" + std::to_string(finalAngle) + ")",
                   finalAngle <= def.upperAngle + kLimitAngleTolerance);
        check.True("revolute motor reaches upper limit (" + std::to_string(finalAngle) + ")",
                   finalAngle >= def.upperAngle - kLimitAngleTolerance);
        check.True("revolute limit overshoot bounded (" + std::to_string(maxAngle) + ")",
                   maxAngle <= def.upperAngle + kLimitOvershootTolerance);
    }

    {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto arm = world.AddBody(DynamicDef(BoxShape(1.0F, 0.2F), Vec2{0.0F, 0.0F}));
        check.True("revolute free motor bodies added", base.Ok() && arm.Ok());
        RevoluteJointDef def{};
        def.bodyA = base.id;
        def.bodyB = arm.id;
        def.enableMotor = true;
        def.motorSpeed = 3.0F;
        def.maxMotorTorque = 50.0F;
        const JointResult joint = world.AddRevoluteJoint(def);
        check.True("revolute free motor added", joint.Ok());
        for (int i = 0; i < 240; ++i) {
            check.True("revolute free motor step", world.Step(kAnalysisDt));
        }
        const Body* body = world.GetBody(arm.id);
        check.True("revolute free motor body exists", body != nullptr);
        if (body != nullptr) {
            check.Near("revolute motor reaches target speed", body->angularVelocity, def.motorSpeed,
                       kMotorSpeedTolerance);
            const Real angle = RelativeAngleToReference(world, joint.id, 0.0F);
            check.True("revolute free motor rotates", angle > 0.5F);
        }
    }

    {
        World world;
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto arm = world.AddBody(DynamicDef(BoxShape(1.0F, 0.2F), Vec2{0.0F, 0.0F}));
        RevoluteJointDef invalid{};
        invalid.bodyA = base.id;
        invalid.bodyB = arm.id;
        invalid.enableLimit = true;
        invalid.lowerAngle = 1.0F;
        invalid.upperAngle = 0.2F;
        check.True("revolute lower>upper rejected",
                   world.AddRevoluteJoint(invalid).error == JointError::InvalidParameter);
        invalid = RevoluteJointDef{};
        invalid.bodyA = base.id;
        invalid.bodyB = base.id;
        check.True("revolute same body rejected",
                   world.AddRevoluteJoint(invalid).error == JointError::SameBody);
    }

    return ExpectChecker(
        check, "revolute limit stops motion at bound and motor converges to target speed");
}

CheckResult PrismaticLimitAndMotor(const CheckContext&) {
    Checker check;

    {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto slider = world.AddBody(DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 0.0F}));
        check.True("prismatic limit bodies added", base.Ok() && slider.Ok());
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
        check.True("prismatic limit joint added", joint.Ok());

        Real maxTranslation = -100.0F;
        for (int i = 0; i < 480; ++i) {
            check.True("prismatic limit step", world.Step(kAnalysisDt));
            const Body* body = world.GetBody(slider.id);
            if (body != nullptr && body->transform.Translation().x > maxTranslation) {
                maxTranslation = body->transform.Translation().x;
            }
        }
        const Body* body = world.GetBody(slider.id);
        check.True("prismatic slider exists", body != nullptr);
        if (body != nullptr) {
            const Real x = body->transform.Translation().x;
            check.True("prismatic limit holds upper bound (" + std::to_string(x) + ")",
                       x <= def.upperTranslation + kLimitPositionTolerance);
            check.True("prismatic motor reaches upper limit (" + std::to_string(x) + ")",
                       x >= def.upperTranslation - kLimitPositionTolerance);
            check.True("prismatic limit overshoot bounded (" + std::to_string(maxTranslation) + ")",
                       maxTranslation <= def.upperTranslation + kLimitPositionOvershoot);
            check.Near("prismatic stays aligned vertically", body->transform.Translation().y, 0.0F,
                       kLimitPositionTolerance);
            check.Near("prismatic angle locked", body->transform.Rotation().Angle(), 0.0F,
                       kLimitAngleTolerance);
        }
        check.True("prismatic joint view exists", world.GetJoint(joint.id) != nullptr);
    }

    {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        const auto base = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 0.0F}));
        const auto slider = world.AddBody(DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 0.0F}));
        check.True("prismatic free motor bodies added", base.Ok() && slider.Ok());
        PrismaticJointDef def{};
        def.bodyA = base.id;
        def.bodyB = slider.id;
        def.localAxisA = Vec2{1.0F, 0.0F};
        def.enableMotor = true;
        def.motorSpeed = 3.0F;
        def.maxMotorForce = 100.0F;
        const JointResult joint = world.AddPrismaticJoint(def);
        check.True("prismatic free motor added", joint.Ok());
        for (int i = 0; i < 240; ++i) {
            check.True("prismatic free motor step", world.Step(kAnalysisDt));
        }
        const Body* body = world.GetBody(slider.id);
        check.True("prismatic free motor body exists", body != nullptr);
        if (body != nullptr) {
            check.Near("prismatic motor reaches target speed", body->linearVelocity.x,
                       def.motorSpeed, kMotorSpeedTolerance);
            check.Near("prismatic free motor vertical velocity", body->linearVelocity.y, 0.0F,
                       kMotorSpeedTolerance);
        }
    }

    return ExpectChecker(check,
                         "prismatic limit stops translation and motor converges to target speed");
}

CheckResult DistanceJointChainStability(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});

    const auto anchor = world.AddBody(StaticDef(BoxShape(0.2F, 0.2F), Vec2{0.0F, 6.0F}));
    check.True("chain anchor added", anchor.Ok());
    std::vector<BodyId> nodes;
    std::vector<Real> jointLengths;
    BodyId previous = anchor.id;
    const int linkCount = 10;
    const Real linkLength = 0.8F;
    for (int i = 1; i <= linkCount; ++i) {
        BodyDef def = DynamicDef(BoxShape(0.2F, 0.2F),
                                 Vec2{0.0F, 6.0F - linkLength * static_cast<Real>(i)}, 1.0F);
        def.material.friction = 0.3F;
        if (i == linkCount) {
            def.linearVelocity = Vec2{1.5F, 0.0F};
        }
        const auto added = world.AddBody(def);
        check.True("chain node added", added.Ok());
        DistanceJointDef jointDef{};
        jointDef.bodyA = previous;
        jointDef.bodyB = added.id;
        jointDef.length = linkLength;
        const JointResult joint = world.AddDistanceJoint(jointDef);
        check.True("distance joint added", joint.Ok());
        nodes.push_back(added.id);
        jointLengths.push_back(linkLength);
        previous = added.id;
    }
    check.True("chain joint count", world.JointCount() == static_cast<std::uint32_t>(linkCount));

    Real maxLength = 0.0F;
    Real maxSpeed = 0.0F;
    bool finite = true;
    for (int step = 0; step < 600; ++step) {
        if (!world.Step(kSceneDt)) {
            check.True("chain step succeeded", false);
            break;
        }
        BodyId previousNode = anchor.id;
        for (int i = 0; i < linkCount; ++i) {
            const Body* bodyA = world.GetBody(previousNode);
            const Body* bodyB = world.GetBody(nodes[static_cast<std::size_t>(i)]);
            if (bodyA == nullptr || bodyB == nullptr) {
                finite = false;
                break;
            }
            const Real length =
                (bodyB->transform.Translation() - bodyA->transform.Translation()).Length();
            if (length > maxLength) {
                maxLength = length;
            }
            if (length > linkLength + kChainLengthTolerance) {
                finite = false;
            }
            if (bodyB->linearVelocity.Length() > maxSpeed) {
                maxSpeed = bodyB->linearVelocity.Length();
            }
            previousNode = nodes[static_cast<std::size_t>(i)];
        }
        if (!finite) {
            break;
        }
    }
    bool allFinite = true;
    for (const BodyId id : nodes) {
        const Body* body = world.GetBody(id);
        if (body == nullptr || !IsFiniteBody(*body)) {
            allFinite = false;
            continue;
        }
        const Vec2 position = body->transform.Translation();
        if (std::fabs(position.x) > kChainFiniteBound ||
            std::fabs(position.y) > kChainFiniteBound) {
            allFinite = false;
        }
    }
    check.True("chain stays finite and bounded", finite && allFinite);
    check.True("chain link length bounded (" + std::to_string(maxLength) + ")",
               maxLength <= linkLength + kChainLengthTolerance);
    check.True("chain speed bounded (" + std::to_string(maxSpeed) + ")", maxSpeed <= 30.0F);
    return ExpectChecker(check, "10-link distance joint chain stays connected and bounded");
}

CheckResult WeldJointDriftUnderLoad(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});

    const auto anchor = world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{0.0F, 5.0F}));
    BodyDef beamDef = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 4.5F}, 2.0F);
    const auto beam = world.AddBody(beamDef);
    check.True("weld bodies added", anchor.Ok() && beam.Ok());

    WeldJointDef def{};
    def.bodyA = anchor.id;
    def.bodyB = beam.id;
    def.localAnchorA = Vec2{0.0F, 0.0F};
    def.localAnchorB = Vec2{0.0F, 0.5F};
    const JointResult joint = world.AddWeldJoint(def);
    check.True("weld joint added", joint.Ok());

    const Body* body = world.GetBody(beam.id);
    check.True("weld beam exists", body != nullptr);
    if (body == nullptr) {
        return Fail(check.Failure());
    }
    const Vec2 initialPosition = body->transform.Translation();
    const Real initialAngle = body->transform.Rotation().Angle();
    Real maxAnchorError = 0.0F;
    Real maxPositionDrift = 0.0F;
    Real maxAngleDrift = 0.0F;
    for (int step = 0; step < 360; ++step) {
        check.True("weld load force applied", world.ApplyForce(beam.id, Vec2{0.0F, -20.0F}));
        check.True("weld load torque applied", world.ApplyTorque(beam.id, 1.5F));
        check.True("weld step succeeded", world.Step(kSceneDt));
        body = world.GetBody(beam.id);
        const JointView* view = world.GetJoint(joint.id);
        if (body == nullptr || view == nullptr) {
            check.True("weld bodies remain", false);
            break;
        }
        const Real anchorError = (view->worldAnchorA - view->worldAnchorB).Length();
        if (anchorError > maxAnchorError) {
            maxAnchorError = anchorError;
        }
        const Real positionDrift = (body->transform.Translation() - initialPosition).Length();
        if (positionDrift > maxPositionDrift) {
            maxPositionDrift = positionDrift;
        }
        const Real angleDrift =
            std::fabs(vectors::WrapAngle(body->transform.Rotation().Angle() - initialAngle));
        if (angleDrift > maxAngleDrift) {
            maxAngleDrift = angleDrift;
        }
    }
    check.True("weld anchor drift bounded (" + std::to_string(maxAnchorError) + ")",
               maxAnchorError <= kWeldAnchorTolerance);
    check.True("weld position drift bounded (" + std::to_string(maxPositionDrift) + ")",
               maxPositionDrift <= kWeldPositionTolerance);
    check.True("weld angle drift bounded (" + std::to_string(maxAngleDrift) + ")",
               maxAngleDrift <= kWeldAngleTolerance);
    return ExpectChecker(check, "weld joint holds anchor position and relative angle under load");
}

CheckResult CollisionFilterMatrix(const CheckContext&) {
    Checker check;
    struct PairCase {
        CollisionFilter a{};
        CollisionFilter b{};
        bool expected = false;
    };
    const CollisionFilter cat1{0x00000001U, 0x00000001U, 0};
    const CollisionFilter cat2{0x00000002U, 0x00000002U, 0};
    const CollisionFilter groupPos1{0x00000001U, 0x00000001U, 5};
    const CollisionFilter groupPos2{0x00000002U, 0x00000002U, 5};
    const CollisionFilter groupNeg1{0x00000001U, 0xFFFFFFFFU, -3};
    const CollisionFilter groupNeg2{0x00000001U, 0xFFFFFFFFU, -3};
    const CollisionFilter diffGroupA{0x00000001U, 0x00000001U, 1};
    const CollisionFilter diffGroupB{0x00000001U, 0x00000001U, 2};
    const CollisionFilter diffGroupBlockB{0x00000002U, 0x00000002U, 2};
    const PairCase cases[] = {
        {CollisionFilter{}, CollisionFilter{}, true},
        {cat1, cat2, false},
        {cat1, cat1, true},
        {groupPos1, groupPos2, true},
        {groupNeg1, groupNeg2, false},
        {diffGroupA, diffGroupB, true},
        {diffGroupA, diffGroupBlockB, false},
    };

    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    std::vector<std::pair<BodyId, BodyId>> expectedPairs;
    for (std::size_t i = 0U; i < std::size(cases); ++i) {
        const Real x = static_cast<Real>(i) * 10.0F;
        BodyDef defA = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{x - 0.25F, 0.0F});
        defA.filter = cases[i].a;
        BodyDef defB = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{x + 0.25F, 0.0F});
        defB.filter = cases[i].b;
        const auto bodyA = world.AddBody(defA);
        const auto bodyB = world.AddBody(defB);
        check.True("filter bodies added", bodyA.Ok() && bodyB.Ok());
        check.True("filter rule matches matrix",
                   ShouldCollide(cases[i].a, cases[i].b) == cases[i].expected);
        if (cases[i].expected) {
            expectedPairs.emplace_back(bodyA.id, bodyB.id);
        }
    }

    check.True("filter world steps", world.Step(kFrameDt));
    const auto events = world.ContactEvents();
    std::size_t beginCount = 0U;
    for (const ContactEvent& event : events) {
        if (event.type != ContactEventType::Begin) {
            continue;
        }
        ++beginCount;
        const auto match = std::find(expectedPairs.begin(), expectedPairs.end(),
                                     std::make_pair(event.bodyA, event.bodyB));
        check.True("filter contact event is an expected pair", match != expectedPairs.end());
        check.True("filter contact event is non-sensor", !event.isSensor);
    }
    check.True("filter contact count matches matrix", beginCount == expectedPairs.size());
    check.True("filter contact manifolds match matrix",
               world.Contacts().size() == expectedPairs.size());
    return ExpectChecker(check,
                         "category/mask/group filter matrix allows and blocks expected pairs");
}

CheckResult SensorBeginEndEventsOnce(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});

    BodyDef sensorDef = StaticDef(BoxShape(1.0F, 1.0F), Vec2{0.0F, 0.0F});
    sensorDef.isSensor = true;
    const auto sensor = world.AddBody(sensorDef);
    check.True("sensor added", sensor.Ok());
    BodyDef moverDef = DynamicDef(CircleShape(0.25F), Vec2{-3.0F, 0.0F});
    moverDef.linearVelocity = Vec2{2.0F, 0.0F};
    moverDef.material.friction = 0.0F;
    moverDef.material.restitution = 0.0F;
    const auto mover = world.AddBody(moverDef);
    check.True("sensor mover added", mover.Ok());

    int beginCount = 0;
    int endCount = 0;
    int eventOrderViolation = 0;
    bool sensorFlagOk = true;
    bool deterministicBodiesOk = true;
    bool nonSensorContactsSeen = false;
    const BodyId expectedA = sensor.id.Index() < mover.id.Index() ? sensor.id : mover.id;
    const BodyId expectedB = sensor.id.Index() < mover.id.Index() ? mover.id : sensor.id;

    const int steps = 240;
    for (int step = 0; step < steps; ++step) {
        check.True("sensor step succeeded", world.Step(kFrameDt));
        if (!world.Contacts().empty()) {
            nonSensorContactsSeen = true;
        }
        bool sawBegin = false;
        bool sawEnd = false;
        for (const ContactEvent& event : world.ContactEvents()) {
            if (!(event.bodyA == expectedA && event.bodyB == expectedB)) {
                deterministicBodiesOk = false;
            }
            if (!event.isSensor) {
                sensorFlagOk = false;
            }
            if (event.type == ContactEventType::Begin) {
                ++beginCount;
                sawBegin = true;
                if (sawEnd) {
                    ++eventOrderViolation;
                }
            } else {
                ++endCount;
                sawEnd = true;
            }
        }
        if (sawBegin && sawEnd) {
            eventOrderViolation += 100;
        }
    }

    check.True("sensor begin emitted exactly once", beginCount == 1);
    check.True("sensor end emitted exactly once", endCount == 1);
    check.True("sensor event order begin before end", eventOrderViolation == 0);
    check.True("sensor events carry sensor flag", sensorFlagOk);
    check.True("sensor event pair deterministic", deterministicBodiesOk);
    check.True("sensor produces no physical contacts", !nonSensorContactsSeen);

    const Body* body = world.GetBody(mover.id);
    check.True("sensor mover exists", body != nullptr);
    if (body != nullptr) {
        const Real elapsed = static_cast<Real>(steps) * kFrameDt;
        check.Near("sensor does not deflect mover x", body->transform.Translation().x,
                   -3.0F + 2.0F * elapsed, kSensorTrajectoryTolerance);
        check.Near("sensor does not deflect mover y", body->transform.Translation().y, 0.0F,
                   kSensorTrajectoryTolerance);
        check.Near("sensor mover preserves velocity", body->linearVelocity.x, 2.0F,
                   kSensorVelocityTolerance);
        check.Near("sensor mover vertical velocity", body->linearVelocity.y, 0.0F,
                   kSensorVelocityTolerance);
        check.True("sensor mover finite", IsFiniteBody(*body));
    }
    return ExpectChecker(check,
                         "sensor emits one deterministic begin and end without physical response");
}

bool BuildStackScene(World& world, BodyId& ground, BodyId& bottom, BodyId& top) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;
    BodyDef groundDef = StaticDef(BoxShape(5.0F, 0.5F), Vec2{0.0F, 0.0F});
    groundDef.material = material;
    const auto groundAdded = world.AddBody(groundDef);
    BodyDef bottomDef = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 1.0F});
    bottomDef.material = material;
    const auto bottomAdded = world.AddBody(bottomDef);
    BodyDef topDef = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 2.0F});
    topDef.material = material;
    const auto topAdded = world.AddBody(topDef);
    ground = groundAdded.id;
    bottom = bottomAdded.id;
    top = topAdded.id;
    return groundAdded.Ok() && bottomAdded.Ok() && topAdded.Ok();
}

void RunSleepSettle(World& world) {
    for (int step = 0; step < 180; ++step) {
        (void)world.Step(kFrameDt);
    }
}

CheckResult IslandSleepAndWakeRules(const CheckContext&) {
    Checker check;

    // Natural island sleep and wake by external impulse.
    {
        World world;
        BodyId ground{};
        BodyId bottom{};
        BodyId top{};
        check.True("sleep scene bodies added", BuildStackScene(world, ground, bottom, top));
        RunSleepSettle(world);
        check.True("sleeping scene extra step", world.Step(kFrameDt));
        WorldStats stats = world.Stats();
        check.True("island naturally sleeps both bodies", stats.sleepingBodies == 2U);
        check.True("sleeping island reports no awake bodies", stats.awakeBodies == 0U);
        check.True("sleeping island performs no solver work",
                   stats.solvedContactConstraints == 0U && stats.solverIterations == 0U);
        const Body* bottomBody = world.GetBody(bottom);
        const Body* topBody = world.GetBody(top);
        check.True("sleeping bodies exist", bottomBody != nullptr && topBody != nullptr);
        if (bottomBody != nullptr && topBody != nullptr) {
            check.True("bottom body asleep", !bottomBody->awake);
            check.True("top body asleep", !topBody->awake);
            check.True("sleeping velocities zeroed",
                       bottomBody->linearVelocity.LengthSquared() <=
                               kSleepSpeedTolerance * kSleepSpeedTolerance &&
                           topBody->linearVelocity.LengthSquared() <=
                               kSleepSpeedTolerance * kSleepSpeedTolerance);
        }
        check.True("external impulse applied to asleep body",
                   world.ApplyLinearImpulse(top, Vec2{0.5F, 1.0F}));
        topBody = world.GetBody(top);
        check.True("impulse wakes target immediately", topBody != nullptr && topBody->awake);
        check.True("post-wake step", world.Step(kFrameDt));
        bottomBody = world.GetBody(bottom);
        topBody = world.GetBody(top);
        check.True("island contact wakes connected body", bottomBody != nullptr &&
                                                              topBody != nullptr &&
                                                              bottomBody->awake && topBody->awake);
        stats = world.Stats();
        check.True("woken island awake count", stats.awakeBodies == 2U);
        check.True("woken island sleeping count zero", stats.sleepingBodies == 0U);
    }

    // Wake by a new moving contact.
    {
        World world;
        BodyId ground{};
        BodyId bottom{};
        BodyId top{};
        check.True("contact wake scene added", BuildStackScene(world, ground, bottom, top));
        RunSleepSettle(world);
        check.True("contact wake pre-step", world.Step(kFrameDt));
        check.True("contact wake precondition sleeping", world.Stats().sleepingBodies == 2U);
        BodyDef kinematicDef{};
        kinematicDef.type = BodyType::Kinematic;
        kinematicDef.shape = BoxShape(0.3F, 0.3F);
        kinematicDef.transform = Transform2{Rot2{}, Vec2{0.0F, 2.8F}};
        kinematicDef.linearVelocity = Vec2{0.0F, -2.0F};
        const auto kinematic = world.AddBody(kinematicDef);
        check.True("moving kinematic added", kinematic.Ok());
        bool woke = false;
        for (int step = 0; step < 30 && !woke; ++step) {
            check.True("contact wake step", world.Step(kFrameDt));
            const Body* topBody = world.GetBody(top);
            const Body* bottomBody = world.GetBody(bottom);
            woke =
                topBody != nullptr && bottomBody != nullptr && topBody->awake && bottomBody->awake;
        }
        check.True("new contact wakes sleeping island", woke);
    }

    // Wake by adding a joint to a sleeping dynamic body.
    {
        World world;
        BodyId ground{};
        BodyId bottom{};
        BodyId top{};
        check.True("joint wake scene added", BuildStackScene(world, ground, bottom, top));
        RunSleepSettle(world);
        check.True("joint wake pre-step", world.Step(kFrameDt));
        check.True("joint wake precondition sleeping", world.Stats().sleepingBodies == 2U);
        const auto anchor = world.AddBody(StaticDef(BoxShape(0.2F, 0.2F), Vec2{0.0F, 4.5F}));
        check.True("joint wake anchor added", anchor.Ok());
        DistanceJointDef def{};
        def.bodyA = anchor.id;
        def.bodyB = top;
        def.localAnchorA = Vec2{0.0F, 0.0F};
        def.localAnchorB = Vec2{0.0F, 0.5F};
        def.length = 2.0F;
        const JointResult joint = world.AddDistanceJoint(def);
        check.True("joint wake joint added", joint.Ok());
        const Body* topBody = world.GetBody(top);
        check.True("joint creation wakes dynamic endpoint", topBody != nullptr && topBody->awake);
        check.True("joint wake step", world.Step(kFrameDt));
        const Body* bottomBody = world.GetBody(bottom);
        topBody = world.GetBody(top);
        check.True("joint wake propagates through island", bottomBody != nullptr &&
                                                               topBody != nullptr &&
                                                               bottomBody->awake && topBody->awake);
    }

    return ExpectChecker(check,
                         "islands sleep together and wake by impulse, contact or joint change");
}

CheckResult RaycastAndRegionQueries(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});

    const auto circle = world.AddBody(StaticDef(CircleShape(1.0F), Vec2{0.0F, 0.0F}));
    const auto box = world.AddBody(StaticDef(BoxShape(1.0F, 1.0F), Vec2{5.0F, 0.0F}));
    const Shape triangle =
        MakePolygon(std::vector<Vec2>{Vec2{-8.0F, 0.0F}, Vec2{-6.0F, 0.0F}, Vec2{-8.0F, 2.0F}})
            .shape;
    const auto polygon = world.AddBody(StaticDef(triangle, Vec2{0.0F, 0.0F}));
    check.True("query bodies added", circle.Ok() && box.Ok() && polygon.Ok());

    RayCastHit hit{};
    check.True("ray hits nearest circle",
               world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 20.0F, hit));
    check.True("ray nearest body is circle", hit.body == circle.id);
    check.Near("ray circle distance", hit.distance, 4.0F, kRayDistanceTolerance);
    check.NearVec("ray circle point", hit.point, Vec2{-1.0F, 0.0F}, kRayPointTolerance);
    check.NearVec("ray circle normal", hit.normal, Vec2{-1.0F, 0.0F}, kRayNormalTolerance);

    RayCastHit missSentinel{};
    missSentinel.distance = -123.0F;
    missSentinel.body = box.id;
    check.True("ray shorter than distance misses",
               !world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 3.0F, missSentinel));
    check.Near("miss leaves outHit untouched", missSentinel.distance, -123.0F, 1.0e-6F);
    check.True("miss leaves hit body untouched", missSentinel.body == box.id);

    check.True("ray hits box from above",
               world.RayCast(Vec2{5.0F, 10.0F}, Vec2{0.0F, -1.0F}, 20.0F, hit));
    check.True("ray box body id", hit.body == box.id);
    check.Near("ray box distance", hit.distance, 9.0F, kRayDistanceTolerance);
    check.NearVec("ray box point", hit.point, Vec2{5.0F, 1.0F}, kRayPointTolerance);
    check.NearVec("ray box normal", hit.normal, Vec2{0.0F, 1.0F}, kRayNormalTolerance);

    check.True("ray starts inside circle",
               world.RayCast(Vec2{0.0F, 0.0F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
    check.True("inside circle body id", hit.body == circle.id);
    check.Near("inside circle distance zero", hit.distance, 0.0F, kRayDistanceTolerance);
    check.NearVec("inside circle point", hit.point, Vec2{0.0F, 0.0F}, kRayPointTolerance);
    check.NearVec("inside circle normal opposes ray", hit.normal, Vec2{-1.0F, 0.0F},
                  kRayNormalTolerance);

    check.True("ray starts inside box",
               world.RayCast(Vec2{5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
    check.True("inside box body id", hit.body == box.id);
    check.Near("inside box distance zero", hit.distance, 0.0F, kRayDistanceTolerance);
    check.NearVec("inside box normal opposes ray", hit.normal, Vec2{-1.0F, 0.0F},
                  kRayNormalTolerance);

    check.True("ray hits convex polygon",
               world.RayCast(Vec2{-2.0F, 1.0F}, Vec2{-1.0F, 0.0F}, 20.0F, hit));
    check.True("polygon body id", hit.body == polygon.id);
    check.Near("polygon ray distance", hit.distance, 5.0F, kRayDistanceTolerance);
    check.NearVec("polygon ray point", hit.point, Vec2{-7.0F, 1.0F}, kRayPointTolerance);
    const Real diagonal = 0.70710678F;
    check.NearVec("polygon ray normal", hit.normal, Vec2{diagonal, diagonal}, kRayNormalTolerance);

    RayCastHit invalidSentinel{};
    invalidSentinel.distance = -77.0F;
    check.True("zero direction rejected",
               !world.RayCast(Vec2{0.0F, 0.0F}, Vec2{0.0F, 0.0F}, 5.0F, invalidSentinel));
    check.True("negative max distance rejected",
               !world.RayCast(Vec2{0.0F, 0.0F}, Vec2{1.0F, 0.0F}, -1.0F, invalidSentinel));
    check.True("non-finite origin rejected",
               !world.RayCast(Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}, Vec2{1.0F, 0.0F},
                              5.0F, invalidSentinel));
    check.True("miss leaves invalid sentinel untouched",
               !world.RayCast(Vec2{0.0F, 10.0F}, Vec2{1.0F, 0.0F}, 20.0F, invalidSentinel));
    check.Near("invalid ray outHit unchanged", invalidSentinel.distance, -77.0F, 1.0e-6F);

    const auto circleRegion = world.QueryAabb(AABB2{Vec2{-1.5F, -1.5F}, Vec2{1.5F, 1.5F}});
    check.True("region query circle only",
               circleRegion.size() == 1U && circleRegion[0] == circle.id);
    const auto touchingRegion = world.QueryAabb(AABB2{Vec2{1.0F, 0.0F}, Vec2{2.0F, 0.5F}});
    check.True("region query includes touching AABB",
               touchingRegion.size() == 1U && touchingRegion[0] == circle.id);
    const auto bothRegion = world.QueryAabb(AABB2{Vec2{-1.0F, -1.0F}, Vec2{6.0F, 1.0F}});
    check.True("region query returns slot order",
               bothRegion.size() == 2U && bothRegion[0] == circle.id && bothRegion[1] == box.id);
    const auto emptyRegion = world.QueryAabb(AABB2{Vec2{20.0F, 20.0F}, Vec2{21.0F, 21.0F}});
    check.True("region query empty far away", emptyRegion.empty());
    const auto invertedRegion = world.QueryAabb(AABB2{Vec2{2.0F, 2.0F}, Vec2{-2.0F, -2.0F}});
    check.True("region query rejects inverted box", invertedRegion.empty());
    const auto nonFiniteRegion = world.QueryAabb(
        AABB2{Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}, Vec2{1.0F, 1.0F}});
    check.True("region query rejects non-finite box", nonFiniteRegion.empty());
    check.True("box removal succeeds", world.RemoveBody(box.id));
    const auto afterRemoval = world.QueryAabb(AABB2{Vec2{-1.0F, -1.0F}, Vec2{6.0F, 1.0F}});
    check.True("region query skips removed body",
               afterRemoval.size() == 1U && afterRemoval[0] == circle.id);
    return ExpectChecker(check,
                         "ray casts return nearest hit, inside normal and region queries sort ids");
}

void BuildPerfWorld(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;
    BodyDef floorDef = StaticDef(BoxShape(11.0F, 0.5F), Vec2{0.0F, 0.0F});
    floorDef.material = material;
    (void)world.AddBody(floorDef);
    BodyDef leftWall = StaticDef(BoxShape(0.5F, 8.0F), Vec2{-10.6F, 8.0F});
    leftWall.material = material;
    (void)world.AddBody(leftWall);
    BodyDef rightWall = StaticDef(BoxShape(0.5F, 8.0F), Vec2{10.6F, 8.0F});
    rightWall.material = material;
    (void)world.AddBody(rightWall);

    const Shape box = BoxShape(0.45F, 0.45F);
    for (int row = 0; row < 10; ++row) {
        for (int column = 0; column < 20; ++column) {
            const Real x = (static_cast<Real>(column) - 9.5F) * 0.95F;
            const Real y = 1.0F + static_cast<Real>(row) * 0.95F;
            BodyDef def = DynamicDef(box, Vec2{x, y});
            def.material = material;
            (void)world.AddBody(def);
        }
    }
}

CheckResult PerfSleepingSceneLowPower(const CheckContext&) {
    Checker check;

    World sleepingWorld;
    BuildPerfWorld(sleepingWorld);
    check.True("sleeping perf scene has 200 dynamic bodies", sleepingWorld.BodyCount() == 203U);

    const Real dt = kFrameDt;
    const int settleSteps = static_cast<int>((kSleepingPerfWarmupTime / dt));
    for (int i = 0; i < settleSteps; ++i) {
        if (!sleepingWorld.Step(dt)) {
            return Fail("sleeping perf warmup step failed");
        }
        if (i > 120 && sleepingWorld.Stats().awakeBodies == 0U) {
            break;
        }
    }
    check.True("sleeping perf warmup step", sleepingWorld.Step(dt));
    WorldStats sleepingStats = sleepingWorld.Stats();
    check.True("all dynamic bodies asleep (" + std::to_string(sleepingStats.sleepingBodies) + ")",
               sleepingStats.sleepingBodies == 200U);
    check.True("sleeping scene awake bodies zero", sleepingStats.awakeBodies == 0U);
    check.True("sleeping scene solved contacts zero", sleepingStats.solvedContactConstraints == 0U);
    check.True("sleeping scene solver iterations zero", sleepingStats.solverIterations == 0U);

#ifdef VECTORS_PHASE04_ENABLE_TIMING
    constexpr int measuredSteps = 120;
#else
    constexpr int measuredSteps = 60;
#endif
#ifdef VECTORS_PHASE04_ENABLE_TIMING
    const auto sleepStart = std::chrono::steady_clock::now();
#endif
    for (int i = 0; i < measuredSteps; ++i) {
        if (!sleepingWorld.Step(dt)) {
            return Fail("measured sleeping step failed");
        }
    }
#ifdef VECTORS_PHASE04_ENABLE_TIMING
    const auto sleepEnd = std::chrono::steady_clock::now();
#endif
    sleepingStats = sleepingWorld.Stats();
    check.True("measured sleeping steps solve no contacts",
               sleepingStats.solvedContactConstraints == 0U);
    check.True("measured sleeping steps have no awake bodies",
               sleepingStats.awakeBodies == 0U && sleepingStats.sleepingBodies == 200U);
    check.True("measured sleeping steps execute no solver iterations",
               sleepingStats.solverIterations == 0U);

    if (!check.Ok()) {
        return Fail(check.Failure());
    }

#ifdef VECTORS_PHASE04_ENABLE_TIMING
    World activeWorld;
    BuildPerfWorld(activeWorld);
    for (int i = 0; i < static_cast<int>(kActivePerfWarmupSteps); ++i) {
        if (!activeWorld.Step(dt)) {
            return Fail("active perf warmup step failed");
        }
    }
    const auto activeStart = std::chrono::steady_clock::now();
    for (int i = 0; i < measuredSteps; ++i) {
        if (!activeWorld.Step(dt)) {
            return Fail("active perf measured step failed");
        }
    }
    const auto activeEnd = std::chrono::steady_clock::now();

    const double sleepingMs =
        std::chrono::duration<double, std::milli>(sleepEnd - sleepStart).count() /
        static_cast<double>(measuredSteps);
    const double activeMs =
        std::chrono::duration<double, std::milli>(activeEnd - activeStart).count() /
        static_cast<double>(measuredSteps);
    const WorldStats activeStats = activeWorld.Stats();
    if (activeStats.solvedContactConstraints == 0U || activeMs <= 0.0) {
        return Fail("active performance reference had no solved work");
    }
    if (sleepingMs > static_cast<double>(kSleepRatioBudget) * activeMs) {
        return Fail("sleeping average " + std::to_string(sleepingMs) +
                    " ms/step exceeds 20% of active " + std::to_string(activeMs) + " ms/step");
    }
    return Pass("sleeping scene " + std::to_string(sleepingMs) + " ms/step <= 20% of active " +
                std::to_string(activeMs) + " ms/step with zero solved contacts");
#else
    return Skip("sleeping/active timing ratio 20% is enforced only in Release builds");
#endif
}

// __APPEND__
} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 04 check (2D world features)", std::cout, std::cerr);
    harness.AddCheck("revolute_pendulum_energy_and_length", &RevolutePendulumEnergyAndLength);
    harness.AddCheck("revolute_limit_and_motor", &RevoluteLimitAndMotor);
    harness.AddCheck("prismatic_limit_and_motor", &PrismaticLimitAndMotor);
    harness.AddCheck("distance_joint_chain_stability", &DistanceJointChainStability);
    harness.AddCheck("weld_joint_drift_under_load", &WeldJointDriftUnderLoad);
    harness.AddCheck("collision_filter_matrix", &CollisionFilterMatrix);
    harness.AddCheck("sensor_begin_end_events_once", &SensorBeginEndEventsOnce);
    harness.AddCheck("island_sleep_and_wake_rules", &IslandSleepAndWakeRules);
    harness.AddCheck("raycast_and_region_queries", &RaycastAndRegionQueries);
    harness.AddCheck("perf_sleeping_scene_low_power", &PerfSleepingSceneLowPower, true);
    return harness.RunCli(argc, argv);
}
