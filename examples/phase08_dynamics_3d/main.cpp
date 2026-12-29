#include "check_harness.hpp"
#include "deterministic_rng.hpp"
#include "performance_scenes.hpp"
#include "state_hash.hpp"

#include "vectors/collision/shapes3d.hpp"
#include "vectors/constraints/joints3d.hpp"
#include "vectors/dynamics/body3.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/quat.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"
#include "vectors/world/world3.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using vectors::BallSocketJoint3Def;
using vectors::Body3;
using vectors::Body3Def;
using vectors::Body3Result;
using vectors::BodyId;
using vectors::BodyType;
using vectors::ContactEvent3;
using vectors::ContactView3;
using vectors::DistanceJoint3Def;
using vectors::FixedJoint3Def;
using vectors::HingeJoint3Def;
using vectors::Joint3Result;
using vectors::Joint3View;
using vectors::MakeBox3;
using vectors::MakeSphere;
using vectors::Material;
using vectors::Quat;
using vectors::Real;
using vectors::Shape3;
using vectors::Shape3Result;
using vectors::SliderJoint3Def;
using vectors::Transform3;
using vectors::Vec3;
using vectors::World3;
using vectors::WorldStats;
using vectors::examples::BuildDenseBoxGrid3D;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DenseGrid3DOptions;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;
using vectors::examples::Skip;
using vectors::examples::WorldStateHash;

using Clock = std::chrono::steady_clock;

// Named tolerances and budgets for Phase 8 checks.
constexpr Real kCheckDt = 1.0F / 60.0F;
constexpr Real kAnalysisDt = 1.0F / 240.0F;
constexpr Real kVelocityTolerance = 1.0e-2F;
constexpr Real kLateralVelocityTolerance = 1.0e-3F;
constexpr Real kPositionTolerance = 2.0e-2F;
constexpr Real kMomentumTolerance = 2.0e-2F;
constexpr Real kRestitutionTolerance = 4.0e-2F;
constexpr Real kTangentTolerance = 3.0e-2F;
constexpr Real kStackPenetrationTolerance = 0.08F;
constexpr Real kStackDriftTolerance = 0.25F;
constexpr Real kStackMinimumCenterY = 0.40F;
constexpr Real kPendulumLengthTolerance = 0.03F;
constexpr Real kPendulumEnergyTolerance = 0.08F;
constexpr Real kHingeLimitTolerance = 0.08F;
constexpr Real kHingeSpeedTolerance = 0.05F;
constexpr Real kSliderPerpendicularTolerance = 0.03F;
constexpr Real kChainAnchorTolerance = 0.15F;
constexpr Real kDistanceLengthTolerance = 0.05F;
constexpr Real kFixedAnchorTolerance = 0.04F;
constexpr Real kFixedAngleTolerance = 0.10F;
#ifdef VECTORS_PHASE08_ENABLE_TIMING
constexpr Real kPerf500BudgetMs = 8.0F;
constexpr Real kSleepingRatioBudget = 0.20F;
constexpr int kSleepingMeasuredSteps = 300;
#endif
constexpr int kSettleLimitSteps = 30 * 60;

class Checker {
public:
    bool True(std::string_view label, bool condition) {
        if (condition) {
            return true;
        }
        FailWith(std::string(label) + " evaluated false");
        return false;
    }

    bool Near(std::string_view label, Real actual, Real expected, Real tolerance) {
        if (std::fabs(actual - expected) <= tolerance) {
            return true;
        }
        FailWith(std::string(label) + ": expected " + std::to_string(expected) + ", got " +
                 std::to_string(actual));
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

bool IsFiniteVec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool IsFiniteBody(const Body3& body) {
    const Quat rotation = body.transform.Rotation();
    return IsFiniteVec(body.transform.Translation()) && std::isfinite(rotation.w) &&
           std::isfinite(rotation.x) && std::isfinite(rotation.y) && std::isfinite(rotation.z) &&
           IsFiniteVec(body.linearVelocity) && IsFiniteVec(body.angularVelocity);
}

bool AllBodiesFinite(const World3& world) {
    for (const Body3& body : world.Bodies()) {
        if (body.active && !IsFiniteBody(body)) {
            return false;
        }
    }
    return true;
}

std::string FormatFixed(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

#ifdef VECTORS_PHASE08_ENABLE_TIMING
double ElapsedMs(Clock::time_point start, Clock::time_point end, int steps) {
    const double total = std::chrono::duration<double, std::milli>(end - start).count();
    return total / static_cast<double>(steps);
}
#endif

Shape3 SphereShape(Real radius) {
    const Shape3Result result = MakeSphere(radius);
    return result.shape;
}

Shape3 BoxShape(const Vec3& halfExtents) {
    const Shape3Result result = MakeBox3(halfExtents);
    return result.shape;
}

Body3Def StaticDef(const Shape3& shape, const Vec3& position) {
    Body3Def def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform3{Quat{}, position};
    def.density = 1.0F;
    return def;
}

Body3Def DynamicDef(const Shape3& shape, const Vec3& position, Real density = 1.0F) {
    Body3Def def = StaticDef(shape, position);
    def.type = BodyType::Dynamic;
    def.density = density;
    return def;
}

CheckResult FreeFallAndProjectileAnalytic(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const Shape3 sphere = SphereShape(0.25F);
    Body3Def faller = DynamicDef(sphere, Vec3{0.0F, 10.0F, 0.0F});
    faller.linearDamping = 0.0F;
    faller.angularDamping = 0.0F;
    Body3Def projectile = DynamicDef(sphere, Vec3{-5.0F, 10.0F, 2.0F});
    projectile.linearDamping = 0.0F;
    projectile.angularDamping = 0.0F;
    projectile.linearVelocity = Vec3{3.0F, 5.0F, -1.0F};
    const Body3Result freeResult = world.AddBody(faller);
    const Body3Result throwResult = world.AddBody(projectile);
    check.True("free-fall body added", freeResult.Ok());
    check.True("projectile body added", throwResult.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    constexpr int kSteps = 180;
    bool allStepsOk = true;
    for (int step = 0; step < kSteps; ++step) {
        if (!world.Step(kAnalysisDt)) {
            allStepsOk = false;
            break;
        }
    }
    check.True("all analytic steps succeeded", allStepsOk);
    const Body3* freeBody = world.GetBody(freeResult.id);
    const Body3* throwBody = world.GetBody(throwResult.id);
    check.True("free-fall body alive", freeBody != nullptr);
    check.True("projectile body alive", throwBody != nullptr);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    const Real elapsed = static_cast<Real>(kSteps) * kAnalysisDt;
    const Real discreteGravityTerm =
        9.81F * kAnalysisDt * kAnalysisDt * 0.5F * static_cast<Real>(kSteps * (kSteps + 1));
    const Real expectedFallY = 10.0F - discreteGravityTerm;
    const Real expectedThrowY = 10.0F + 5.0F * elapsed - discreteGravityTerm;
    const Real expectedThrowX = -5.0F + 3.0F * elapsed;
    const Real expectedThrowZ = 2.0F - elapsed;
    const Real maxVelocityError = std::max(
        std::fabs(freeBody->linearVelocity.y + 9.81F * elapsed),
        std::max(std::fabs(freeBody->linearVelocity.x), std::fabs(freeBody->linearVelocity.z)));
    const Real maxPositionError = std::max(
        std::fabs(freeBody->transform.Translation().y - expectedFallY),
        std::max(std::fabs(throwBody->transform.Translation().y - expectedThrowY),
                 std::max(std::fabs(throwBody->transform.Translation().x - expectedThrowX),
                          std::fabs(throwBody->transform.Translation().z - expectedThrowZ))));
    check.Near("free-fall velocity y", freeBody->linearVelocity.y, -9.81F * elapsed,
               kVelocityTolerance);
    check.Near("free-fall position y", freeBody->transform.Translation().y, expectedFallY,
               kPositionTolerance);
    check.Near("free-fall lateral velocity x", freeBody->linearVelocity.x, 0.0F,
               kLateralVelocityTolerance);
    check.Near("free-fall lateral velocity z", freeBody->linearVelocity.z, 0.0F,
               kLateralVelocityTolerance);
    check.Near("projectile velocity x", throwBody->linearVelocity.x, 3.0F,
               kLateralVelocityTolerance);
    check.Near("projectile velocity z", throwBody->linearVelocity.z, -1.0F,
               kLateralVelocityTolerance);
    check.Near("projectile position x", throwBody->transform.Translation().x, expectedThrowX,
               kPositionTolerance);
    check.Near("projectile position y", throwBody->transform.Translation().y, expectedThrowY,
               kPositionTolerance);
    check.Near("projectile position z", throwBody->transform.Translation().z, expectedThrowZ,
               kPositionTolerance);
    check.True("analytic bodies finite", AllBodiesFinite(world));
    return ExpectChecker(
        check,
        "180 steps: max velocity error " + FormatFixed(static_cast<double>(maxVelocityError), 6) +
            " m/s, max position error " + FormatFixed(static_cast<double>(maxPositionError), 6) +
            " m at t=" + FormatFixed(static_cast<double>(elapsed), 3) + " s");
}

CheckResult RestitutionAndMomentumOblique(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("zero gravity set", world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
    const Shape3 sphere = SphereShape(0.5F);
    Material elastic{};
    elastic.friction = 0.0F;
    elastic.restitution = 0.8F;
    Body3Def defA = DynamicDef(sphere, Vec3{-0.51F, 0.0F, 0.0F}, 1.0F);
    defA.material = elastic;
    defA.linearVelocity = Vec3{2.0F, 0.5F, -0.75F};
    Body3Def defB = DynamicDef(sphere, Vec3{0.51F, 0.0F, 0.0F}, 2.0F);
    defB.material = elastic;
    defB.linearVelocity = Vec3{-1.0F, 0.0F, 0.25F};
    const Body3Result a = world.AddBody(defA);
    const Body3Result b = world.AddBody(defB);
    check.True("body A added", a.Ok());
    check.True("body B added", b.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
    const Vec3 initialVelocityA = defA.linearVelocity;
    const Vec3 initialVelocityB = defB.linearVelocity;
    const Vec3 initialMomentum =
        initialVelocityA * world.GetBody(a.id)->mass + initialVelocityB * world.GetBody(b.id)->mass;

    bool touched = false;
    Vec3 contactNormal{1.0F, 0.0F, 0.0F};
    bool allStepsOk = true;
    for (int step = 0; step < 240; ++step) {
        if (!world.Step(kAnalysisDt)) {
            allStepsOk = false;
            break;
        }
        if (!touched && world.Stats().contactConstraints > 0U) {
            touched = true;
            for (const ContactView3& contact : world.Contacts()) {
                if (contact.bodyA == a.id && contact.bodyB == b.id) {
                    contactNormal = contact.manifold.normal;
                } else if (contact.bodyA == b.id && contact.bodyB == a.id) {
                    contactNormal = -contact.manifold.normal;
                }
            }
        }
    }
    check.True("all collision steps succeeded", allStepsOk);
    check.True("oblique contact occurred", touched);
    const Body3* bodyA = world.GetBody(a.id);
    const Body3* bodyB = world.GetBody(b.id);
    check.True("body A alive", bodyA != nullptr);
    check.True("body B alive", bodyB != nullptr);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
    const Vec3 finalMomentum =
        bodyA->linearVelocity * bodyA->mass + bodyB->linearVelocity * bodyB->mass;
    const Real momentumError = (finalMomentum - initialMomentum).Length();
    const Vec3 relativeBefore = initialVelocityB - initialVelocityA;
    const Vec3 relativeAfter = bodyB->linearVelocity - bodyA->linearVelocity;
    const Real normalBefore = vectors::Dot(relativeBefore, contactNormal);
    const Real normalAfter = vectors::Dot(relativeAfter, contactNormal);
    const Vec3 tangentBefore = relativeBefore - contactNormal * normalBefore;
    const Vec3 tangentAfter = relativeAfter - contactNormal * normalAfter;
    const Real tangentError = (tangentAfter - tangentBefore).Length();
    const Real expectedSeparation = -0.8F * normalBefore;
    check.True("bodies approached along contact normal", normalBefore < 0.0F);
    check.True("momentum error " + FormatFixed(static_cast<double>(momentumError), 6) + " <= 0.02",
               momentumError <= kMomentumTolerance);
    check.True("tangential relative velocity error " +
                   FormatFixed(static_cast<double>(tangentError), 6) + " <= 0.03",
               tangentError <= kTangentTolerance);
    check.Near("separation speed", normalAfter, expectedSeparation, kRestitutionTolerance);
    check.True("bodies separated", normalAfter > 0.0F);
    return ExpectChecker(
        check, "normal approach " + FormatFixed(static_cast<double>(normalBefore), 4) +
                   " m/s -> separation " + FormatFixed(static_cast<double>(normalAfter), 4) +
                   " m/s (expected " + FormatFixed(static_cast<double>(expectedSeparation), 4) +
                   "), momentum error " + FormatFixed(static_cast<double>(momentumError), 6) +
                   ", tangent error " + FormatFixed(static_cast<double>(tangentError), 6));
}

CheckResult FrictionIncline(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const Real angle = vectors::kPi / 12.0F; // 15 degrees.
    const Real friction = 0.45F;
    const Real initialSpeed = 2.0F;
    const Real rampHalfLength = 5.0F;
    const Real rampHalfThickness = 0.2F;
    const Real boxHalf = 0.25F;
    const Real startAlongRamp = 3.5F;
    const Quat rotation = Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, angle);
    const Vec3 uphill = rotation.Rotate(Vec3{1.0F, 0.0F, 0.0F});
    const Vec3 downhill = -uphill;
    const Vec3 rampUp = rotation.Rotate(Vec3{0.0F, 1.0F, 0.0F});
    const Vec3 startPosition =
        rotation.Rotate(Vec3{startAlongRamp, rampHalfThickness + boxHalf, 0.0F});
    const Real gravityComponent = 9.81F * std::sin(angle);
    const Real frictionComponent = friction * 9.81F * std::cos(angle);
    const Real deceleration = frictionComponent - gravityComponent;
    check.True("incline configuration is friction dominated", deceleration > 0.0F);
    const Real expectedStopDistance = initialSpeed * initialSpeed / (2.0F * deceleration);
    const Real expectedSpeedAtHalfSecond = initialSpeed - deceleration * 0.5F;

    Material material{};
    material.friction = friction;
    material.restitution = 0.0F;
    Body3Def rampDef =
        StaticDef(BoxShape(Vec3{rampHalfLength, rampHalfThickness, 2.0F}), Vec3{0.0F, 0.0F, 0.0F});
    rampDef.transform = Transform3{rotation, Vec3{0.0F, 0.0F, 0.0F}};
    rampDef.material = material;
    Body3Def boxDef = DynamicDef(BoxShape(Vec3{boxHalf, boxHalf, boxHalf}), startPosition);
    boxDef.transform = Transform3{rotation, startPosition};
    boxDef.linearVelocity = downhill * initialSpeed;
    boxDef.material = material;
    const Body3Result ramp = world.AddBody(rampDef);
    const Body3Result box = world.AddBody(boxDef);
    check.True("ramp added", ramp.Ok());
    check.True("sliding box added", box.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    Real speedAtHalfSecond = 0.0F;
    bool hasHalfSecondSample = false;
    bool allStepsOk = true;
    for (int step = 0; step < 180; ++step) {
        if (!world.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
        if (step == 29) {
            const Body3* current = world.GetBody(box.id);
            if (current == nullptr) {
                return Fail("sliding box disappeared");
            }
            speedAtHalfSecond = vectors::Dot(current->linearVelocity, downhill);
            hasHalfSecondSample = true;
        }
    }
    check.True("all incline steps succeeded", allStepsOk);
    check.True("half-second speed sample captured", hasHalfSecondSample);
    const Body3* current = world.GetBody(box.id);
    check.True("sliding box alive", current != nullptr);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
    const Vec3 displacement = current->transform.Translation() - startPosition;
    const Real travel = vectors::Dot(displacement, downhill);
    const Real normalOffset = vectors::Dot(displacement, rampUp);
    const Real finalSpeed = vectors::Dot(current->linearVelocity, downhill);
    check.Near("speed at 0.5 s", speedAtHalfSecond, expectedSpeedAtHalfSecond, 0.10F);
    check.Near("stopping distance", travel, expectedStopDistance, 0.12F);
    check.True("box stops on incline (final downhill speed " +
                   FormatFixed(static_cast<double>(finalSpeed), 5) + ")",
               std::fabs(finalSpeed) <= 0.05F);
    check.Near("box remains on ramp surface", normalOffset, 0.0F, 0.03F);
    check.True("incline bodies finite", AllBodiesFinite(world));
    return ExpectChecker(
        check, "mu " + FormatFixed(static_cast<double>(friction), 2) + ", analytic decel " +
                   FormatFixed(static_cast<double>(deceleration), 4) + " m/s^2; speed@0.5s " +
                   FormatFixed(static_cast<double>(speedAtHalfSecond), 4) + " vs " +
                   FormatFixed(static_cast<double>(expectedSpeedAtHalfSecond), 4) +
                   ", stop distance " + FormatFixed(static_cast<double>(travel), 4) + " vs " +
                   FormatFixed(static_cast<double>(expectedStopDistance), 4) + " m");
}

CheckResult Stack10BoxesStable15s(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    Body3Def floorDef = StaticDef(BoxShape(Vec3{6.0F, 0.5F, 6.0F}), Vec3{0.0F, -0.5F, 0.0F});
    floorDef.material = floorMaterial;
    check.True("floor added", world.AddBody(floorDef).Ok());

    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.0F;
    const Shape3 boxShape = BoxShape(Vec3{0.45F, 0.45F, 0.45F});
    std::vector<BodyId> boxes;
    std::vector<Vec3> initialPositions;
    constexpr int kBoxCount = 10;
    for (int i = 0; i < kBoxCount; ++i) {
        Body3Def def = DynamicDef(boxShape, Vec3{0.0F, 0.46F + static_cast<Real>(i) * 0.92F, 0.0F});
        def.material = boxMaterial;
        const Body3Result result = world.AddBody(def);
        check.True("stack box added", result.Ok());
        if (result.Ok()) {
            boxes.push_back(result.id);
            initialPositions.push_back(def.transform.Translation());
        }
    }
    check.True("stack has 10 dynamic boxes", boxes.size() == kBoxCount);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    constexpr int kStackSteps = 15 * 60;
    Real maxPenetration = 0.0F;
    bool allStepsOk = true;
    for (int step = 0; step < kStackSteps; ++step) {
        if (!world.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
        for (const ContactView3& contact : world.Contacts()) {
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
            }
        }
    }
    check.True("all 900 stack steps succeeded", allStepsOk);
    check.True("stack bodies finite", AllBodiesFinite(world));
    Real maxDrift = 0.0F;
    Real minCenterY = 1.0e9F;
    Real maxSpeed = 0.0F;
    for (std::size_t i = 0U; i < boxes.size(); ++i) {
        const Body3* body = world.GetBody(boxes[i]);
        check.True("stack box alive", body != nullptr);
        if (body == nullptr) {
            continue;
        }
        const Vec3 position = body->transform.Translation();
        maxDrift = std::max(maxDrift, std::max(std::fabs(position.x - initialPositions[i].x),
                                               std::fabs(position.z - initialPositions[i].z)));
        minCenterY = std::min(minCenterY, position.y);
        maxSpeed = std::max(maxSpeed, body->linearVelocity.Length());
    }
    const WorldStats stats = world.Stats();
    check.True("max penetration " + FormatFixed(static_cast<double>(maxPenetration), 5) +
                   " m <= 0.08 m",
               maxPenetration <= kStackPenetrationTolerance);
    check.True("max horizontal drift " + FormatFixed(static_cast<double>(maxDrift), 5) +
                   " m <= 0.25 m",
               maxDrift <= kStackDriftTolerance);
    check.True("no box sinks through floor (min center y " +
                   FormatFixed(static_cast<double>(minCenterY), 4) + ")",
               minCenterY >= kStackMinimumCenterY);
    check.True("stack is asleep after 15 s (sleeping " + std::to_string(stats.sleepingBodies) +
                   ", awake " + std::to_string(stats.awakeBodies) + ")",
               stats.sleepingBodies == static_cast<std::uint32_t>(kBoxCount) &&
                   stats.awakeBodies == 0U);
    check.True("sleeping stack solved zero constraints", stats.solvedContactConstraints == 0U);
    return ExpectChecker(check,
                         "10 boxes stable for 15 s (max penetration " +
                             FormatFixed(static_cast<double>(maxPenetration), 5) + " m, drift " +
                             FormatFixed(static_cast<double>(maxDrift), 5) + " m, min center y " +
                             FormatFixed(static_cast<double>(minCenterY), 4) + " m, max speed " +
                             FormatFixed(static_cast<double>(maxSpeed), 5) + " m/s, sleeping " +
                             std::to_string(stats.sleepingBodies) + "/10)");
}

CheckResult BallSocketPendulum3D(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const auto anchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{0.0F, 5.0F, 0.0F}));
    Body3Def bobDef = DynamicDef(SphereShape(0.2F), Vec3{1.0F, 5.0F, 0.0F});
    bobDef.linearDamping = 0.0F;
    bobDef.angularDamping = 0.0F;
    const auto bob = world.AddBody(bobDef);
    check.True("anchor added", anchor.Ok());
    check.True("bob added", bob.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
    BallSocketJoint3Def joint{};
    joint.bodyA = anchor.id;
    joint.bodyB = bob.id;
    joint.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
    joint.localAnchorB = Vec3{-1.0F, 0.0F, 0.0F};
    const Joint3Result jointResult = world.AddBallSocketJoint(joint);
    check.True("ball-socket joint added", jointResult.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    const Real gravity = 9.81F;
    const Body3* initialBob = world.GetBody(bob.id);
    const Real mass = initialBob->mass;
    const Real energyScale = mass * gravity * 1.0F;
    Real maxAnchorError = 0.0F;
    Real maxNormalizedEnergy = 0.0F;
    bool allStepsOk = true;
    constexpr int kPendulumSteps = 4 * 240;
    for (int step = 0; step < kPendulumSteps; ++step) {
        if (!world.Step(kAnalysisDt)) {
            allStepsOk = false;
            break;
        }
        const Joint3View* view = world.GetJoint(jointResult.id);
        const Body3* current = world.GetBody(bob.id);
        if (view == nullptr || current == nullptr) {
            return Fail("pendulum joint or body disappeared");
        }
        maxAnchorError =
            std::max(maxAnchorError, (view->worldAnchorB - view->worldAnchorA).Length());
        const Quat rotation = current->transform.Rotation();
        const Vec3 localAngular = rotation.Conjugate().Rotate(current->angularVelocity);
        const Real kineticLinear = 0.5F * mass * current->linearVelocity.LengthSquared();
        const Real kineticAngular =
            0.5F * vectors::Dot(localAngular, current->inertia * localAngular);
        const Real potential = mass * gravity * (current->transform.Translation().y - 5.0F);
        const Real normalizedEnergy =
            std::fabs(kineticLinear + kineticAngular + potential) / energyScale;
        maxNormalizedEnergy = std::max(maxNormalizedEnergy, normalizedEnergy);
    }
    check.True("all pendulum steps succeeded", allStepsOk);
    check.True("anchor error " + FormatFixed(static_cast<double>(maxAnchorError), 5) +
                   " m <= 0.03 m",
               maxAnchorError <= kPendulumLengthTolerance);
    check.True("normalized energy drift " +
                   FormatFixed(static_cast<double>(maxNormalizedEnergy), 5) + " <= 0.08",
               maxNormalizedEnergy <= kPendulumEnergyTolerance);
    check.True("pendulum bodies finite", AllBodiesFinite(world));
    return ExpectChecker(check, "4 s pendulum: max anchor error " +
                                    FormatFixed(static_cast<double>(maxAnchorError), 6) +
                                    " m, max normalized energy drift " +
                                    FormatFixed(static_cast<double>(maxNormalizedEnergy), 6));
}

CheckResult HingeLimitAndMotor3D(const CheckContext&) {
    Checker check;
    const Shape3 cube = BoxShape(Vec3{0.5F, 0.5F, 0.5F});
    Real motorSpeedError = 0.0F;
    bool finite = true;
    {
        World3 world;
        check.True("hinge world gravity zeroed", world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        check.True("hinge bodies added", anchor.Ok() && body.Ok());
        HingeJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAxisA = Vec3{0.0F, 1.0F, 0.0F};
        def.enableMotor = true;
        def.motorSpeed = 2.0F;
        def.maxMotorTorque = 50.0F;
        const Joint3Result hinge = world.AddHingeJoint(def);
        check.True("hinge motor joint added", hinge.Ok());
        check.True("hinge initial spin set",
                   world.SetAngularVelocity(body.id, Vec3{4.0F, 0.0F, -3.0F}));
        if (!check.Ok()) {
            return Fail(check.Failure());
        }
        for (int step = 0; step < 90; ++step) {
            check.True("hinge motor step", world.Step(kCheckDt));
        }
        const Body3* current = world.GetBody(body.id);
        check.True("hinge body alive", current != nullptr);
        if (current != nullptr) {
            const Real axisSpeed = vectors::Dot(current->angularVelocity, Vec3{0.0F, 1.0F, 0.0F});
            motorSpeedError = std::fabs(axisSpeed - 2.0F);
            const Real perpendicularSpeed =
                (current->angularVelocity - Vec3{0.0F, axisSpeed, 0.0F}).Length();
            check.Near("hinge motor axis speed", axisSpeed, 2.0F, kHingeSpeedTolerance);
            check.True("hinge perpendicular angular speed " +
                           FormatFixed(static_cast<double>(perpendicularSpeed), 5) + " <= 0.02",
                       perpendicularSpeed <= 0.02F);
        }
        finite = finite && AllBodiesFinite(world);
    }
    Real limitAngle = 0.0F;
    Real limitAxisSpeed = 0.0F;
    {
        World3 world;
        check.True("hinge limit gravity zeroed", world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        check.True("hinge limit bodies added", anchor.Ok() && body.Ok());
        HingeJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAxisA = Vec3{0.0F, 1.0F, 0.0F};
        def.enableLimit = true;
        def.lowerAngle = -0.4F;
        def.upperAngle = 0.4F;
        def.enableMotor = true;
        def.motorSpeed = 3.0F;
        def.maxMotorTorque = 50.0F;
        const Joint3Result hinge = world.AddHingeJoint(def);
        check.True("hinge limit joint added", hinge.Ok());
        if (!check.Ok()) {
            return Fail(check.Failure());
        }
        for (int step = 0; step < 120; ++step) {
            check.True("hinge limit step", world.Step(kCheckDt));
        }
        const Body3* current = world.GetBody(body.id);
        check.True("hinge limit body alive", current != nullptr);
        if (current != nullptr) {
            const Quat relative = current->transform.Rotation();
            limitAngle = 2.0F * std::atan2(relative.y, relative.w);
            limitAxisSpeed =
                std::fabs(vectors::Dot(current->angularVelocity, Vec3{0.0F, 1.0F, 0.0F}));
            check.True("hinge limit reached angle " +
                           FormatFixed(static_cast<double>(limitAngle), 4),
                       limitAngle >= 0.4F - kHingeLimitTolerance);
            check.True("hinge limit holds angle " +
                           FormatFixed(static_cast<double>(limitAngle), 4) + " <= 0.48",
                       limitAngle <= 0.4F + kHingeLimitTolerance);
            check.True("hinge stopped at limit (axis speed " +
                           FormatFixed(static_cast<double>(limitAxisSpeed), 5) + ")",
                       limitAxisSpeed <= kHingeSpeedTolerance);
        }
        finite = finite && AllBodiesFinite(world);
    }
    check.True("hinge bodies finite", finite);
    return ExpectChecker(
        check, "motor axis speed error " + FormatFixed(static_cast<double>(motorSpeedError), 5) +
                   " rad/s; limited angle " + FormatFixed(static_cast<double>(limitAngle), 4) +
                   " rad at 0.4 limit, axis speed " +
                   FormatFixed(static_cast<double>(limitAxisSpeed), 5) + " rad/s");
}

CheckResult SliderLimitAndMotor3D(const CheckContext&) {
    Checker check;
    const Shape3 cube = BoxShape(Vec3{0.4F, 0.4F, 0.4F});
    Real motorSpeedError = 0.0F;
    Real limitTranslationError = 0.0F;
    {
        World3 world;
        check.True("slider world gravity zeroed", world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        check.True("slider bodies added", anchor.Ok() && body.Ok());
        SliderJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAxisA = Vec3{1.0F, 0.0F, 0.0F};
        def.enableLimit = true;
        def.lowerTranslation = 0.0F;
        def.upperTranslation = 1.0F;
        def.enableMotor = true;
        def.motorSpeed = 3.0F;
        def.maxMotorForce = 100.0F;
        const Joint3Result joint = world.AddSliderJoint(def);
        check.True("slider limit joint added", joint.Ok());
        check.True("slider angular velocity set",
                   world.SetAngularVelocity(body.id, Vec3{2.0F, -5.0F, 3.0F}));
        check.True("slider perpendicular velocity set",
                   world.SetLinearVelocity(body.id, Vec3{0.0F, 4.0F, -2.0F}));
        if (!check.Ok()) {
            return Fail(check.Failure());
        }
        for (int step = 0; step < 120; ++step) {
            check.True("slider limit step", world.Step(kCheckDt));
        }
        const Body3* current = world.GetBody(body.id);
        check.True("slider limit body alive", current != nullptr);
        if (current != nullptr) {
            const Vec3 position = current->transform.Translation();
            limitTranslationError = std::fabs(position.x - 1.0F);
            const Real perpendicular = std::max(std::fabs(position.y), std::fabs(position.z));
            check.Near("slider limit translation", position.x, 1.0F, 0.05F);
            check.True("slider perpendicular offset " +
                           FormatFixed(static_cast<double>(perpendicular), 5) + " <= 0.03",
                       perpendicular <= kSliderPerpendicularTolerance);
            check.True("slider stopped at limit (speed " +
                           FormatFixed(static_cast<double>(current->linearVelocity.x), 5) + ")",
                       std::fabs(current->linearVelocity.x) <= 0.05F);
            check.True("slider rotation locked (speed " +
                           FormatFixed(static_cast<double>(current->angularVelocity.Length()), 5) +
                           ")",
                       current->angularVelocity.Length() <= 0.05F);
        }
    }
    {
        World3 world;
        check.True("slider motor gravity zeroed", world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        check.True("slider motor bodies added", anchor.Ok() && body.Ok());
        SliderJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAxisA = Vec3{1.0F, 0.0F, 0.0F};
        def.enableMotor = true;
        def.motorSpeed = 3.0F;
        def.maxMotorForce = 100.0F;
        const Joint3Result joint = world.AddSliderJoint(def);
        check.True("slider motor joint added", joint.Ok());
        if (!check.Ok()) {
            return Fail(check.Failure());
        }
        for (int step = 0; step < 90; ++step) {
            check.True("slider motor step", world.Step(kCheckDt));
        }
        const Body3* current = world.GetBody(body.id);
        check.True("slider motor body alive", current != nullptr);
        if (current != nullptr) {
            motorSpeedError = std::fabs(current->linearVelocity.x - 3.0F);
            check.Near("slider motor axial speed", current->linearVelocity.x, 3.0F, 0.05F);
            check.True("slider motor perpendicular speed",
                       std::fabs(current->linearVelocity.y) <= kSliderPerpendicularTolerance &&
                           std::fabs(current->linearVelocity.z) <= kSliderPerpendicularTolerance);
        }
    }
    return ExpectChecker(
        check, "motor speed error " + FormatFixed(static_cast<double>(motorSpeedError), 5) +
                   " m/s; limit translation error " +
                   FormatFixed(static_cast<double>(limitTranslationError), 5) + " m");
}

CheckResult JointedChainStable3D(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const Shape3 linkShape = SphereShape(0.2F);
    const auto anchor = world.AddBody(StaticDef(linkShape, Vec3{0.0F, 8.0F, 0.0F}));
    check.True("chain anchor added", anchor.Ok());
    constexpr int kLinkCount = 7;
    std::vector<BodyId> links;
    std::vector<vectors::JointId> joints;
    BodyId previous = anchor.id;
    for (int i = 0; i < kLinkCount; ++i) {
        Body3Def def = DynamicDef(linkShape, Vec3{0.0F, 7.6F - 0.5F * static_cast<Real>(i), 0.0F});
        if (i == 0) {
            def.linearVelocity = Vec3{1.5F, 0.0F, 0.5F};
        }
        const Body3Result added = world.AddBody(def);
        check.True("chain link added", added.Ok());
        if (!added.Ok()) {
            return Fail(check.Failure());
        }
        BallSocketJoint3Def joint{};
        joint.bodyA = previous;
        joint.bodyB = added.id;
        joint.localAnchorA = Vec3{0.0F, -0.2F, 0.0F};
        joint.localAnchorB = Vec3{0.0F, 0.2F, 0.0F};
        const Joint3Result jointResult = world.AddBallSocketJoint(joint);
        check.True("chain joint added", jointResult.Ok());
        links.push_back(added.id);
        joints.push_back(jointResult.id);
        previous = added.id;
    }
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
    Real maxAnchorError = 0.0F;
    bool allStepsOk = true;
    for (int step = 0; step < 600; ++step) {
        if (!world.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
        for (const Joint3View& view : world.Joints()) {
            maxAnchorError =
                std::max(maxAnchorError, (view.worldAnchorB - view.worldAnchorA).Length());
        }
    }
    check.True("all 600 chain steps succeeded", allStepsOk);
    check.True("chain bodies finite", AllBodiesFinite(world));
    check.True("chain joints finite", world.JointCount() == static_cast<std::uint32_t>(kLinkCount));
    check.True("chain bodies connected",
               world.BodyCount() == static_cast<std::uint32_t>(kLinkCount + 1));
    check.True("max chain anchor error " + FormatFixed(static_cast<double>(maxAnchorError), 5) +
                   " m <= 0.15 m",
               maxAnchorError <= kChainAnchorTolerance);
    for (std::size_t i = 0U; i < links.size(); ++i) {
        check.True("chain link alive", world.ContainsBody(links[i]));
        check.True("chain joint alive", world.ContainsJoint(joints[i]));
    }
    return ExpectChecker(check, "7-link ball-socket chain simulated 10 s: max anchor error " +
                                    FormatFixed(static_cast<double>(maxAnchorError), 6) +
                                    " m, no NaN, all 7 joints intact");
}

CheckResult DistanceAndFixedJointsStable3D(const CheckContext&) {
    Checker check;
    Real maxDistanceError = 0.0F;
    Real maxFixedAnchorError = 0.0F;
    Real maxFixedAngleError = 0.0F;
    {
        World3 world;
        check.True("distance world gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{0.0F, 5.0F, 0.0F}));
        Body3Def bobDef = DynamicDef(SphereShape(0.2F), Vec3{1.0F, 5.0F, 0.0F}, 500.0F);
        bobDef.linearVelocity = Vec3{0.0F, 0.0F, 3.0F};
        const auto bob = world.AddBody(bobDef);
        check.True("distance bodies added", anchor.Ok() && bob.Ok());
        DistanceJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = bob.id;
        def.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
        def.localAnchorB = Vec3{0.0F, 0.0F, 0.0F};
        def.length = 1.0F;
        const Joint3Result joint = world.AddDistanceJoint(def);
        check.True("distance joint added", joint.Ok());
        if (!check.Ok()) {
            return Fail(check.Failure());
        }
        for (int step = 0; step < 360; ++step) {
            check.True("distance load applied",
                       world.ApplyForce(bob.id, Vec3{0.0F, -100.0F, 0.0F}));
            check.True("distance step", world.Step(kCheckDt));
            const Joint3View* view = world.GetJoint(joint.id);
            const Body3* current = world.GetBody(bob.id);
            if (view == nullptr || current == nullptr) {
                return Fail("distance joint or body disappeared");
            }
            const Real length =
                (current->transform.Translation() - Vec3{0.0F, 5.0F, 0.0F}).Length();
            maxDistanceError = std::max(maxDistanceError, std::fabs(length - 1.0F));
        }
        check.True("distance bodies finite", AllBodiesFinite(world));
    }
    {
        World3 world;
        check.True("fixed world gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{0.0F, 4.0F, 0.0F}));
        Body3Def bodyDef =
            DynamicDef(BoxShape(Vec3{0.25F, 0.25F, 0.25F}), Vec3{0.0F, 3.75F, 0.0F}, 5.0F);
        bodyDef.linearVelocity = Vec3{0.5F, 0.0F, -0.5F};
        bodyDef.angularVelocity = Vec3{1.0F, 2.0F, -1.0F};
        const auto body = world.AddBody(bodyDef);
        check.True("fixed bodies added", anchor.Ok() && body.Ok());
        FixedJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
        def.localAnchorB = Vec3{0.0F, 0.25F, 0.0F};
        const Joint3Result joint = world.AddFixedJoint(def);
        check.True("fixed joint added", joint.Ok());
        if (!check.Ok()) {
            return Fail(check.Failure());
        }
        for (int step = 0; step < 300; ++step) {
            check.True("fixed load applied", world.ApplyForce(body.id, Vec3{8.0F, 0.0F, 0.0F}));
            check.True("fixed step", world.Step(kCheckDt));
            const Joint3View* view = world.GetJoint(joint.id);
            const Body3* current = world.GetBody(body.id);
            if (view == nullptr || current == nullptr) {
                return Fail("fixed joint or body disappeared");
            }
            maxFixedAnchorError =
                std::max(maxFixedAnchorError, (view->worldAnchorB - view->worldAnchorA).Length());
            const Quat rotation = current->transform.Rotation();
            const Real angle = 2.0F * std::acos(std::clamp(std::fabs(rotation.w), 0.0F, 1.0F));
            maxFixedAngleError = std::max(maxFixedAngleError, angle);
        }
        check.True("fixed bodies finite", AllBodiesFinite(world));
    }
    check.True("max distance error " + FormatFixed(static_cast<double>(maxDistanceError), 5) +
                   " m <= 0.05 m",
               maxDistanceError <= kDistanceLengthTolerance);
    check.True("max fixed anchor error " +
                   FormatFixed(static_cast<double>(maxFixedAnchorError), 5) + " m <= 0.04 m",
               maxFixedAnchorError <= kFixedAnchorTolerance);
    check.True("max fixed orientation error " +
                   FormatFixed(static_cast<double>(maxFixedAngleError), 5) + " rad <= 0.10 rad",
               maxFixedAngleError <= kFixedAngleTolerance);
    return ExpectChecker(
        check,
        "under load: max distance error " + FormatFixed(static_cast<double>(maxDistanceError), 5) +
            " m, fixed anchor error " + FormatFixed(static_cast<double>(maxFixedAnchorError), 5) +
            " m, fixed angle error " + FormatFixed(static_cast<double>(maxFixedAngleError), 5) +
            " rad");
}

bool BuildDeterministicScene3D(World3& world, std::uint64_t seed) {
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.05F;
    Body3Def floorDef = StaticDef(BoxShape(Vec3{10.0F, 0.5F, 10.0F}), Vec3{0.0F, -0.5F, 0.0F});
    floorDef.material = floorMaterial;
    if (!world.AddBody(floorDef).Ok()) {
        return false;
    }
    const Shape3 stackBox = BoxShape(Vec3{0.45F, 0.45F, 0.45F});
    for (int i = 0; i < 4; ++i) {
        Body3Def def =
            DynamicDef(stackBox, Vec3{-4.0F, 0.46F + static_cast<Real>(i) * 0.92F, 0.0F});
        def.material = boxMaterial;
        if (!world.AddBody(def).Ok()) {
            return false;
        }
    }
    DeterministicRng rng(seed);
    const auto randomReal = [&rng](Real low, Real high) {
        const double unit = rng.NextUnitDouble();
        return low + static_cast<Real>(unit) * (high - low);
    };
    const Shape3 ball = SphereShape(0.25F);
    for (int i = 0; i < 6; ++i) {
        Material ballMaterial{};
        ballMaterial.friction = 0.3F;
        ballMaterial.restitution = 0.4F;
        Body3Def def =
            DynamicDef(ball, Vec3{-2.0F + static_cast<Real>(i) * 0.9F,
                                  4.0F + randomReal(0.0F, 3.0F), randomReal(-1.5F, 1.5F)});
        def.linearVelocity =
            Vec3{randomReal(-1.5F, 1.5F), randomReal(0.0F, 1.0F), randomReal(-1.5F, 1.5F)};
        def.material = ballMaterial;
        if (!world.AddBody(def).Ok()) {
            return false;
        }
    }
    const auto anchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{4.0F, 6.0F, 0.0F}));
    const auto bob = world.AddBody(DynamicDef(SphereShape(0.2F), Vec3{5.0F, 6.0F, 0.0F}, 2.0F));
    if (!anchor.Ok() || !bob.Ok()) {
        return false;
    }
    BallSocketJoint3Def pendulum{};
    pendulum.bodyA = anchor.id;
    pendulum.bodyB = bob.id;
    pendulum.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
    pendulum.localAnchorB = Vec3{-1.0F, 0.0F, 0.0F};
    if (!world.AddBallSocketJoint(pendulum).Ok()) {
        return false;
    }
    const auto chainAnchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{0.0F, 6.0F, 2.0F}));
    if (!chainAnchor.Ok()) {
        return false;
    }
    BodyId previous = chainAnchor.id;
    for (int i = 0; i < 3; ++i) {
        const auto link =
            world.AddBody(DynamicDef(BoxShape(Vec3{0.2F, 0.2F, 0.2F}),
                                     Vec3{0.0F, 5.4F - static_cast<Real>(i) * 0.6F, 2.0F}));
        if (!link.Ok()) {
            return false;
        }
        DistanceJoint3Def distance{};
        distance.bodyA = previous;
        distance.bodyB = link.id;
        distance.length = 0.6F;
        if (!world.AddDistanceJoint(distance).Ok()) {
            return false;
        }
        previous = link.id;
    }
    const auto hingeAnchor =
        world.AddBody(StaticDef(BoxShape(Vec3{0.25F, 0.25F, 0.25F}), Vec3{2.0F, 1.5F, 2.0F}));
    const auto hingeBody =
        world.AddBody(DynamicDef(BoxShape(Vec3{0.25F, 0.25F, 0.25F}), Vec3{2.0F, 1.5F, 2.0F}));
    if (!hingeAnchor.Ok() || !hingeBody.Ok()) {
        return false;
    }
    HingeJoint3Def hinge{};
    hinge.bodyA = hingeAnchor.id;
    hinge.bodyB = hingeBody.id;
    hinge.localAxisA = Vec3{0.0F, 1.0F, 0.0F};
    hinge.enableLimit = true;
    hinge.lowerAngle = -0.5F;
    hinge.upperAngle = 0.5F;
    hinge.enableMotor = true;
    hinge.motorSpeed = 1.0F;
    hinge.maxMotorTorque = 10.0F;
    if (!world.AddHingeJoint(hinge).Ok()) {
        return false;
    }
    const auto sliderAnchor =
        world.AddBody(StaticDef(BoxShape(Vec3{0.25F, 0.25F, 0.25F}), Vec3{-1.0F, 1.0F, 3.0F}));
    const auto sliderBody =
        world.AddBody(DynamicDef(BoxShape(Vec3{0.25F, 0.25F, 0.25F}), Vec3{-1.0F, 1.0F, 3.0F}));
    if (!sliderAnchor.Ok() || !sliderBody.Ok()) {
        return false;
    }
    SliderJoint3Def slider{};
    slider.bodyA = sliderAnchor.id;
    slider.bodyB = sliderBody.id;
    slider.localAxisA = Vec3{1.0F, 0.0F, 0.0F};
    slider.enableLimit = true;
    slider.lowerTranslation = -0.5F;
    slider.upperTranslation = 0.5F;
    slider.enableMotor = true;
    slider.motorSpeed = 0.8F;
    slider.maxMotorForce = 20.0F;
    if (!world.AddSliderJoint(slider).Ok()) {
        return false;
    }
    Body3Def sensorDef = StaticDef(BoxShape(Vec3{1.0F, 0.25F, 1.0F}), Vec3{1.5F, 1.0F, -2.0F});
    sensorDef.isSensor = true;
    sensorDef.material = floorMaterial;
    return world.AddBody(sensorDef).Ok();
}

CheckResult DeterminismRepeatability3D(const CheckContext& context) {
    Checker check;
    World3 first;
    World3 second;
    check.True("first replay scene built", BuildDeterministicScene3D(first, context.seed));
    check.True("second replay scene built", BuildDeterministicScene3D(second, context.seed));
    check.True("replay scenes have joints",
               first.JointCount() >= 6U && second.JointCount() == first.JointCount());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
    constexpr int kReplaySteps = 180;
    bool allStepsOk = true;
    for (int step = 0; step < kReplaySteps; ++step) {
        if (!first.Step(kCheckDt) || !second.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
        if (!first.Contacts().empty() || true) {
            // Contacts are intentionally left untouched; the final hash covers them.
        }
    }
    check.True("all replay steps succeeded", allStepsOk);
    check.True("replay worlds remain finite", AllBodiesFinite(first) && AllBodiesFinite(second));
    const std::uint64_t firstHash = WorldStateHash(first);
    const std::uint64_t secondHash = WorldStateHash(second);
    check.True("replay state hashes match", firstHash == secondHash);
    check.True("replay body counts match",
               first.BodyCount() == second.BodyCount() && first.BodyCount() > 10U);
    std::ostringstream detail;
    detail << "seed " << context.seed << ", " << kReplaySteps << " steps, bodyCount "
           << first.BodyCount() << ", jointCount " << first.JointCount() << ", hash 0x" << std::hex
           << std::setw(16) << std::setfill('0') << firstHash;
    return ExpectChecker(check, detail.str());
}

CheckResult Perf500Bodies3D(const CheckContext&) {
    Checker check;
    World3 world;
    DenseGrid3DOptions options{};
    check.True("500-body dense 3D scene built", BuildDenseBoxGrid3D(world, options));
    check.True("dense scene has 500 dynamic + 1 static bodies", world.BodyCount() == 501U);
    // Free fall lands around step 20; the 5-layer grid stays in dense contact
    // until it sleeps at about step 105. Keep warmup and measured windows
    // inside that active interval so the timing covers steady contact solving.
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    constexpr int kWarmup = 30;
    constexpr int kMeasured = 60;
#else
    constexpr int kWarmup = 30;
    constexpr int kMeasured = 2;
#endif
    bool warmupOk = true;
    for (int step = 0; step < kWarmup; ++step) {
        if (!world.Step(kCheckDt)) {
            warmupOk = false;
            break;
        }
    }
    check.True("dense warmup steps succeeded", warmupOk);
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    const auto start = Clock::now();
#endif
    bool measuredOk = true;
    for (int step = 0; step < kMeasured; ++step) {
        if (!world.Step(kCheckDt)) {
            measuredOk = false;
            break;
        }
    }
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    const auto end = Clock::now();
#endif
    check.True("measured dense steps succeeded", measuredOk);
    check.True("dense scene remains finite", AllBodiesFinite(world));
    const WorldStats stats = world.Stats();
    check.True("dense scene stats track 501 bodies", stats.bodyCount == 501U);
    check.True("dense scene solves contacts", stats.solvedContactConstraints > 0U);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    const double averageMs = ElapsedMs(start, end, kMeasured);
    if (averageMs > static_cast<double>(kPerf500BudgetMs)) {
        return Fail("500-body average " + FormatFixed(averageMs, 4) +
                    " ms/step exceeds 8.0 ms/step budget");
    }
    return Pass(std::to_string(kMeasured) + " measured steps: " + FormatFixed(averageMs, 4) +
                " ms/step <= 8.0 ms/step (" + std::to_string(stats.bodyCount) + " bodies, " +
                std::to_string(stats.contactConstraints) + " contacts, " +
                std::to_string(stats.solvedContactConstraints) + " solved)");
#else
    return Skip("500-body 8.0 ms/step timing budget is enforced only in Release builds");
#endif
}

CheckResult PerfResting3DLowPower(const CheckContext&) {
    Checker check;
    DenseGrid3DOptions options{};
    options.columns = 10;
    options.rows = 10;
    options.layers = 2;
    options.spacing = 0.92F;
    options.firstCenterY = 0.46F;
    options.floorFriction = 0.6F;
    const std::uint32_t dynamicCount =
        static_cast<std::uint32_t>(options.columns * options.rows * options.layers);
    World3 resting;
    check.True("resting 3D scene built", BuildDenseBoxGrid3D(resting, options));
    check.True("resting scene has 200 dynamic + 1 static bodies",
               resting.BodyCount() == dynamicCount + 1U);
    int settleSteps = 0;
    for (; settleSteps < kSettleLimitSteps; ++settleSteps) {
        if (!resting.Step(kCheckDt)) {
            return Fail("resting settle step failed");
        }
        if (settleSteps > 120 && resting.Stats().awakeBodies == 0U) {
            break;
        }
    }
    if (!resting.Step(kCheckDt)) {
        return Fail("resting early-exit step failed");
    }
    WorldStats sleepingStats = resting.Stats();
    check.True("resting scene settles (" + std::to_string(settleSteps) + " steps)",
               sleepingStats.awakeBodies == 0U && sleepingStats.sleepingBodies == dynamicCount);
    check.True("resting scene solves zero contacts", sleepingStats.solvedContactConstraints == 0U);
    check.True("resting scene runs zero solver iterations", sleepingStats.solverIterations == 0U);
    check.True("resting scene remains finite", AllBodiesFinite(resting));
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    constexpr int kMeasuredSleepSteps = kSleepingMeasuredSteps;
#else
    constexpr int kMeasuredSleepSteps = 5;
#endif
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    const auto sleepStart = Clock::now();
#endif
    bool sleepingStepsOk = true;
    for (int step = 0; step < kMeasuredSleepSteps; ++step) {
        if (!resting.Step(kCheckDt)) {
            sleepingStepsOk = false;
            break;
        }
    }
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    const auto sleepEnd = Clock::now();
#endif
    check.True("measured sleeping steps succeeded", sleepingStepsOk);
    sleepingStats = resting.Stats();
    check.True("measured sleeping steps solve zero contacts",
               sleepingStats.solvedContactConstraints == 0U);
    check.True("measured sleeping steps have zero awake bodies", sleepingStats.awakeBodies == 0U);
    check.True("measured sleeping steps run zero solver iterations",
               sleepingStats.solverIterations == 0U);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
#ifdef VECTORS_PHASE08_ENABLE_TIMING
    World3 active;
    if (!BuildDenseBoxGrid3D(active, options)) {
        return Fail("active reference 3D scene build failed");
    }
    for (int step = 0; step < 5; ++step) {
        if (!active.Step(kCheckDt)) {
            return Fail("active reference warmup step failed");
        }
    }
    constexpr int kActiveMeasured = 20;
    const auto activeStart = Clock::now();
    for (int step = 0; step < kActiveMeasured; ++step) {
        if (!active.Step(kCheckDt)) {
            return Fail("active reference measured step failed");
        }
    }
    const auto activeEnd = Clock::now();
    const WorldStats activeStats = active.Stats();
    if (activeStats.solvedContactConstraints == 0U) {
        return Fail("active reference had no solved contacts");
    }
    const double sleepingMs = ElapsedMs(sleepStart, sleepEnd, kMeasuredSleepSteps);
    const double activeMs = ElapsedMs(activeStart, activeEnd, kActiveMeasured);
    if (activeMs <= 0.0) {
        return Fail("active reference timing is non-positive");
    }
    const double ratio = sleepingMs / activeMs;
    if (ratio > static_cast<double>(kSleepingRatioBudget)) {
        return Fail("sleeping average " + FormatFixed(sleepingMs, 5) +
                    " ms/step exceeds 20% of active " + FormatFixed(activeMs, 4) + " ms/step");
    }
    return Pass("sleeping " + FormatFixed(sleepingMs, 5) + " ms/step vs active " +
                FormatFixed(activeMs, 4) + " ms/step (" + FormatFixed(ratio * 100.0, 2) +
                "%), solved contacts 0, awake bodies 0 after " + std::to_string(settleSteps) +
                " settle steps");
#else
    return Skip("sleeping/active timing ratio 20% is enforced only in Release builds "
                "(sleep counters passed)");
#endif
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 08 check (3D dynamics, joints and queries)", std::cout,
                    std::cerr);
    harness.AddCheck("free_fall_and_projectile_3d_analytic", &FreeFallAndProjectileAnalytic);
    harness.AddCheck("restitution_and_momentum_3d_oblique", &RestitutionAndMomentumOblique);
    harness.AddCheck("friction_incline_3d", &FrictionIncline);
    harness.AddCheck("stack_10_boxes_3d_stable_15s", &Stack10BoxesStable15s);
    harness.AddCheck("ball_socket_pendulum_3d", &BallSocketPendulum3D);
    harness.AddCheck("hinge_limit_and_motor_3d", &HingeLimitAndMotor3D);
    harness.AddCheck("slider_limit_and_motor_3d", &SliderLimitAndMotor3D);
    harness.AddCheck("jointed_chain_or_ragdoll_3d_stable", &JointedChainStable3D);
    harness.AddCheck("distance_and_fixed_joints_3d_stable", &DistanceAndFixedJointsStable3D);
    harness.AddCheck("determinism_3d_repeatability", &DeterminismRepeatability3D);
    harness.AddCheck("perf_500_bodies_3d", &Perf500Bodies3D, true);
    harness.AddCheck("perf_resting_3d_low_power", &PerfResting3DLowPower, true);
    return harness.RunCli(argc, argv);
}
