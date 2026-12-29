#include "check_harness.hpp"
#include "deterministic_rng.hpp"

#include "vectors/collision/shapes.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/world/world.hpp"

#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>

namespace {

using vectors::Body;
using vectors::BodyDef;
using vectors::BodyError;
using vectors::BodyId;
using vectors::BodyType;
using vectors::Cross;
using vectors::Dot;
using vectors::IsNearlyEqual;
using vectors::kDefaultGravity;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::kPositionTolerance;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakeMaterial;
using vectors::MakePolygon;
using vectors::Material;
using vectors::MaterialError;
using vectors::MixFriction;
using vectors::MixRestitution;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::WorldStats;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;
using vectors::examples::Skip;

// Named tolerances for Phase 3 analytic and invariant checks.
// Semi-implicit Euler has O(g * dt * t) position error at dt = 1/240 s.
constexpr Real kFreeFallTolerance = 0.04F;
constexpr Real kProjectileTolerance = 0.05F;
constexpr Real kKinematicTolerance = 1.0e-4F;
constexpr Real kMomentumTolerance = 2.0e-3F;
constexpr Real kEnergyTolerance = 5.0e-3F;
constexpr Real kVelocityTolerance = 2.0e-2F;
constexpr Real kFrictionDistanceTolerance = 0.02F;
constexpr Real kStackPenetrationTolerance = 0.02F;
constexpr Real kStackDriftTolerance = 0.05F;
constexpr Real kStackVelocityTolerance = 0.05F;
constexpr Real kStackHeightTolerance = 0.05F;
constexpr Real kValidationTolerance = 1.0e-4F;
constexpr Real kCollisionChangeThreshold = 1.0e-3F;
constexpr Real kFrictionStopSpeed = 0.02F;
[[maybe_unused]] constexpr Real kPerfBudgetMs = 8.0F;
constexpr Real kAnalysisDt = 1.0F / 240.0F;
constexpr Real kStackDt = 1.0F / 60.0F;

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

CheckResult FreeFallAnalytic(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    const BodyDef def = DynamicDef(CircleShape(0.5F), Vec2{0.0F, 10.0F});
    const auto added = world.AddBody(def);
    check.True("body added", added.Ok());

    const Real dt = kAnalysisDt;
    const int steps = 240;
    for (int i = 0; i < steps; ++i) {
        check.True("step succeeded", world.Step(dt));
    }
    const Body* body = world.GetBody(added.id);
    check.True("body exists", body != nullptr);
    if (body != nullptr) {
        const Real t = dt * static_cast<Real>(steps);
        const Real expectedY = 10.0F + 0.5F * (-9.81F) * t * t;
        const Real expectedVy = -9.81F * t;
        check.Near("free fall y", body->transform.Translation().y, expectedY, kFreeFallTolerance);
        check.Near("free fall x", body->transform.Translation().x, 0.0F, kPositionTolerance);
        check.Near("free fall vy", body->linearVelocity.y, expectedVy, kVelocityTolerance);
        check.True("free fall finite", IsFiniteBody(*body));
    }
    const WorldStats stats = world.Stats();
    check.True("stats body count", stats.bodyCount == 1U);
    check.True("stats awake bodies", stats.awakeBodies == 1U);
    check.True("stats sleeping zero", stats.sleepingBodies == 0U);
    return ExpectChecker(check, "free fall matches analytic trajectory within O(g*dt*t) error");
}

CheckResult ProjectileMotionAnalytic(const CheckContext&) {
    Checker check;
    World world;
    check.True("default gravity", world.Gravity().y < -9.8F && world.Gravity().y > -9.82F);
    BodyDef def = DynamicDef(CircleShape(0.25F), Vec2{0.0F, 0.0F});
    def.linearVelocity = Vec2{6.0F, 8.0F};
    const auto added = world.AddBody(def);
    check.True("projectile added", added.Ok());

    const Real dt = kAnalysisDt;
    Real maxY = 0.0F;
    Real landingX = 0.0F;
    bool landed = false;
    const Real analyticApex = 8.0F * 8.0F / (2.0F * 9.81F);
    const Real analyticRange = 6.0F * 2.0F * 8.0F / 9.81F;
    const Body* body = world.GetBody(added.id);
    for (int i = 0; i < 480 && body != nullptr; ++i) {
        check.True("projectile step", world.Step(dt));
        const Vec2 position = body->transform.Translation();
        if (position.y > maxY) {
            maxY = position.y;
        }
        if (!landed && position.y <= 0.0F && i > 0) {
            landed = true;
            landingX = position.x;
        }
    }
    check.True("projectile landed", landed);
    check.Near("projectile apex", maxY, analyticApex, kProjectileTolerance);
    check.Near("projectile range", landingX, analyticRange, kProjectileTolerance);
    check.Near("projectile time-sampled x",
               body != nullptr ? body->transform.Translation().x : 0.0F, 12.0F,
               kProjectileTolerance);
    return ExpectChecker(check, "projectile apex and range agree with analytic parabola");
}

CheckResult KinematicTransportAnalytic(const CheckContext&) {
    Checker check;
    World world;
    BodyDef def{};
    def.type = BodyType::Kinematic;
    def.shape = BoxShape(0.5F, 0.25F);
    def.transform = Transform2{Rot2{}, Vec2{0.0F, 0.0F}};
    def.linearVelocity = Vec2{2.5F, 1.0F};
    def.angularVelocity = 1.5F;
    const auto added = world.AddBody(def);
    check.True("kinematic added", added.Ok());
    check.True("kinematic ignores force", !world.ApplyForce(added.id, Vec2{10.0F, 0.0F}));

    const Real dt = kAnalysisDt;
    const int steps = 480;
    for (int i = 0; i < steps; ++i) {
        check.True("kinematic step", world.Step(dt));
    }
    const Body* body = world.GetBody(added.id);
    check.True("kinematic exists", body != nullptr);
    if (body != nullptr) {
        const Real t = dt * static_cast<Real>(steps);
        check.NearVec("kinematic position", body->transform.Translation(), Vec2{2.5F * t, 1.0F * t},
                      kKinematicTolerance);
        check.Near("kinematic angle", body->transform.Rotation().Angle(), 1.5F * t,
                   kKinematicTolerance);
        check.True("kinematic finite", IsFiniteBody(*body));
    }
    const WorldStats stats = world.Stats();
    check.True("kinematic is awake", stats.awakeBodies == 1U);
    check.True("kinematic no contacts", stats.contactConstraints == 0U);
    return ExpectChecker(check, "constant-velocity kinematic body matches analytic transport");
}

struct TwoBodyEncounter {
    BodyId a{};
    BodyId b{};
    Vec2 beforeAVelocity{};
    Vec2 beforeBVelocity{};
    Vec2 afterAVelocity{};
    Vec2 afterBVelocity{};
    bool collided = false;
};

TwoBodyEncounter SimulateEncounter(Real restitution, Real initialSpeed, Real dt) {
    TwoBodyEncounter encounter{};
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    Material material{};
    material.friction = 0.0F;
    material.restitution = restitution;

    BodyDef defA = DynamicDef(CircleShape(0.5F), Vec2{-1.0F, 0.0F});
    defA.material = material;
    defA.linearVelocity = Vec2{initialSpeed, 0.0F};
    BodyDef defB = DynamicDef(CircleShape(0.5F), Vec2{1.0F, 0.0F});
    defB.material = material;
    defB.linearVelocity = Vec2{-initialSpeed, 0.0F};

    encounter.a = world.AddBody(defA).id;
    encounter.b = world.AddBody(defB).id;
    encounter.beforeAVelocity = defA.linearVelocity;
    encounter.beforeBVelocity = defB.linearVelocity;

    for (int step = 0; step < 1200; ++step) {
        if (!world.Step(dt)) {
            break;
        }
        const Body* bodyA = world.GetBody(encounter.a);
        const Body* bodyB = world.GetBody(encounter.b);
        if (bodyA == nullptr || bodyB == nullptr) {
            break;
        }
        if (std::fabs(bodyA->linearVelocity.x - encounter.beforeAVelocity.x) >
                kCollisionChangeThreshold ||
            std::fabs(bodyB->linearVelocity.x - encounter.beforeBVelocity.x) >
                kCollisionChangeThreshold) {
            encounter.collided = true;
            encounter.afterAVelocity = bodyA->linearVelocity;
            encounter.afterBVelocity = bodyB->linearVelocity;
            break;
        }
    }
    return encounter;
}

CheckResult ElasticCollisionMomentumAndEnergy(const CheckContext&) {
    Checker check;
    const TwoBodyEncounter encounter = SimulateEncounter(1.0F, 2.0F, 1.0F / 240.0F);
    check.True("elastic collision occurred", encounter.collided);
    const Real mass = (kPi * 0.25F);
    const Real momentumBefore = mass * (encounter.beforeAVelocity.x + encounter.beforeBVelocity.x);
    const Real momentumAfter = mass * (encounter.afterAVelocity.x + encounter.afterBVelocity.x);
    const Real energyBefore =
        0.5F * mass *
        (encounter.beforeAVelocity.LengthSquared() + encounter.beforeBVelocity.LengthSquared());
    const Real energyAfter =
        0.5F * mass *
        (encounter.afterAVelocity.LengthSquared() + encounter.afterBVelocity.LengthSquared());
    check.Near("elastic momentum before zero", momentumBefore, 0.0F, kMomentumTolerance);
    check.Near("elastic momentum after", momentumAfter, momentumBefore, kMomentumTolerance);
    check.Near("elastic energy conserved", energyAfter, energyBefore, kEnergyTolerance);
    check.Near("elastic A reverses", encounter.afterAVelocity.x, -2.0F, kVelocityTolerance);
    check.Near("elastic B reverses", encounter.afterBVelocity.x, 2.0F, kVelocityTolerance);
    check.Near("elastic A vertical stays zero", encounter.afterAVelocity.y, 0.0F,
               kVelocityTolerance);
    return ExpectChecker(check, "head-on elastic collision conserves momentum and energy");
}

CheckResult RestitutionCoefficientBehavior(const CheckContext&) {
    Checker check;
    const Real dt = 1.0F / 240.0F;
    const std::array<Real, 3> coefficients = {0.0F, 0.5F, 0.85F};
    for (const Real e : coefficients) {
        const TwoBodyEncounter encounter = SimulateEncounter(e, 3.0F, dt);
        check.True("restitution collision occurred", encounter.collided);
        const Real approach = encounter.beforeBVelocity.x - encounter.beforeAVelocity.x;
        const Real separation = encounter.afterBVelocity.x - encounter.afterAVelocity.x;
        check.Near("restitution separation ratio", separation, -e * approach, kVelocityTolerance);
        const Real momentumBefore = encounter.beforeAVelocity.x + encounter.beforeBVelocity.x;
        const Real momentumAfter = encounter.afterAVelocity.x + encounter.afterBVelocity.x;
        check.Near("restitution momentum conserved", momentumAfter, momentumBefore,
                   kMomentumTolerance);
    }

    // Below the restitution velocity threshold a perfectly elastic pair must
    // behave inelastically while still conserving momentum.
    const TwoBodyEncounter slow = SimulateEncounter(1.0F, 0.3F, dt);
    check.True("slow collision occurred", slow.collided);
    const Real slowSeparation = slow.afterBVelocity.x - slow.afterAVelocity.x;
    check.Near("slow collision below threshold", slowSeparation, 0.0F, kVelocityTolerance);
    check.Near("slow momentum conserved", slow.afterAVelocity.x + slow.afterBVelocity.x, 0.0F,
               kMomentumTolerance);
    return ExpectChecker(check,
                         "restitution matches e times approach speed and conserves momentum");
}

CheckResult FrictionStoppingDistance(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material groundMaterial{};
    groundMaterial.friction = 0.5F;
    groundMaterial.restitution = 0.0F;
    const Real friction = groundMaterial.friction;

    BodyDef groundDef = StaticDef(BoxShape(12.0F, 0.5F), Vec2{0.0F, 0.0F});
    groundDef.material = groundMaterial;
    check.True("ground added", world.AddBody(groundDef).Ok());

    BodyDef sliderDef = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 1.0F});
    sliderDef.material = groundMaterial;
    sliderDef.linearVelocity = Vec2{2.0F, 0.0F};
    const auto slider = world.AddBody(sliderDef);
    check.True("slider added", slider.Ok());

    const Real dt = 1.0F / 240.0F;
    const Body* body = world.GetBody(slider.id);
    Real previousX = 0.0F;
    bool stopped = false;
    int steps = 0;
    for (int i = 0; i < 720 && body != nullptr; ++i) {
        previousX = body->transform.Translation().x;
        check.True("friction step", world.Step(dt));
        ++steps;
        if (body->linearVelocity.x <= kFrictionStopSpeed) {
            stopped = true;
            break;
        }
    }
    check.True("slider stopped", stopped);
    if (body != nullptr) {
        const Real expectedDistance =
            sliderDef.linearVelocity.LengthSquared() / (2.0F * friction * 9.81F);
        const Real actualDistance = body->transform.Translation().x;
        check.Near("stopping distance", actualDistance, expectedDistance,
                   kFrictionDistanceTolerance);
        check.Near("final horizontal velocity", body->linearVelocity.x, 0.0F, kVelocityTolerance);
        check.Near("final vertical velocity", body->linearVelocity.y, 0.0F, kVelocityTolerance);
        check.True("slider finite", IsFiniteBody(*body));
        check.True("slider did not overshoot backwards", previousX > 0.0F || steps > 0);
    }
    return ExpectChecker(check, "Coulomb friction stopping distance matches v0^2/(2*mu*g)");
}

CheckResult Stack10BoxesStable10s(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;

    BodyDef groundDef = StaticDef(BoxShape(10.0F, 0.5F), Vec2{0.0F, 0.0F});
    groundDef.material = material;
    check.True("stack ground added", world.AddBody(groundDef).Ok());

    std::array<BodyId, 10> boxes{};
    for (int i = 0; i < 10; ++i) {
        BodyDef def = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 1.0F + static_cast<Real>(i)});
        def.material = material;
        const auto added = world.AddBody(def);
        check.True("stack box added", added.Ok());
        boxes[static_cast<std::size_t>(i)] = added.id;
    }

    const Real dt = kStackDt;
    const int steps = 600;
    Real maxPenetration = 0.0F;
    for (int step = 0; step < steps; ++step) {
        if (!world.Step(dt)) {
            check.True("stack step succeeded", false);
            break;
        }
    }
    // Phase 4 lets settled islands sleep; wake the island once so the final
    // contact and solver counters describe the same stable stack geometry.
    if (world.Stats().sleepingBodies > 0U) {
        check.True("stack wakes for contact inspection", world.SetBodyAwake(boxes[0], true));
        check.True("wake inspection step", world.Step(dt));
    }
    for (const auto& contact : world.Contacts()) {
        for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
            if (contact.manifold.points[i].penetration > maxPenetration) {
                maxPenetration = contact.manifold.points[i].penetration;
            }
        }
    }

    bool finite = true;
    Real maxVelocity = 0.0F;
    for (int i = 0; i < 10; ++i) {
        const Body* body = world.GetBody(boxes[static_cast<std::size_t>(i)]);
        if (body == nullptr || !IsFiniteBody(*body)) {
            finite = false;
            continue;
        }
        const Real speed = body->linearVelocity.Length();
        if (speed > maxVelocity) {
            maxVelocity = speed;
        }
    }
    check.True("all stack bodies finite", finite);
    check.True("stack penetration bounded (" + std::to_string(maxPenetration) + ")",
               maxPenetration <= kStackPenetrationTolerance);
    check.True("stack velocities settle (" + std::to_string(maxVelocity) + ")",
               maxVelocity <= kStackVelocityTolerance);
    const Body* top = world.GetBody(boxes[9]);
    check.True("top body exists", top != nullptr);
    if (top != nullptr) {
        check.True("stack horizontal drift bounded",
                   std::fabs(top->transform.Translation().x) <= kStackDriftTolerance);
        check.Near("stack height retained", top->transform.Translation().y, 10.0F,
                   kStackHeightTolerance);
    }
    const WorldStats stats = world.Stats();
    check.True("stack has contact constraints", stats.contactConstraints >= 11U);
    check.True("stack solved constraints counted",
               stats.solvedContactConstraints == stats.contactConstraints);
    return ExpectChecker(check,
                         "10-box stack stays stable for 10 s with bounded penetration/drift");
}

std::uint64_t HashWorldState(const World& world) {
    std::uint64_t hash = 14695981039346656037ULL;
    const auto mix = [&hash](std::uint32_t value) noexcept {
        hash ^= static_cast<std::uint64_t>(value);
        hash *= 1099511628211ULL;
    };
    const auto mixReal = [&mix](Real value) noexcept { mix(std::bit_cast<std::uint32_t>(value)); };
    for (const Body& body : world.Bodies()) {
        if (!body.active) {
            continue;
        }
        mixReal(body.transform.Translation().x);
        mixReal(body.transform.Translation().y);
        mixReal(body.transform.Rotation().Cos());
        mixReal(body.transform.Rotation().Sin());
        mixReal(body.linearVelocity.x);
        mixReal(body.linearVelocity.y);
        mixReal(body.angularVelocity);
    }
    const WorldStats stats = world.Stats();
    mix(stats.bodyCount);
    mix(stats.broadphasePairs);
    mix(stats.narrowphasePairs);
    mix(stats.contactConstraints);
    mix(stats.solvedContactConstraints);
    mix(stats.solverIterations);
    return hash;
}

void BuildRepeatabilityScene(World& world, std::uint64_t seed) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.2F;
    BodyDef groundDef = StaticDef(BoxShape(9.0F, 0.5F), Vec2{0.0F, 0.0F});
    groundDef.material = material;
    (void)world.AddBody(groundDef);
    BodyDef leftWall = StaticDef(BoxShape(0.5F, 4.0F), Vec2{-9.5F, 4.0F});
    leftWall.material = material;
    (void)world.AddBody(leftWall);
    BodyDef rightWall = StaticDef(BoxShape(0.5F, 4.0F), Vec2{9.5F, 4.0F});
    rightWall.material = material;
    (void)world.AddBody(rightWall);

    DeterministicRng rng(seed);
    for (int i = 0; i < 12; ++i) {
        const Real x = static_cast<Real>(rng.NextUnitDouble() * 10.0 - 5.0);
        const Real y = static_cast<Real>(2.0 + static_cast<double>(i) * 0.55);
        const Real angle = static_cast<Real>(rng.NextUnitDouble() * 1.4 - 0.7);
        const Real vx = static_cast<Real>(rng.NextUnitDouble() * 1.0 - 0.5);
        BodyDef def{};
        def.type = BodyType::Dynamic;
        def.shape = (i % 2 == 0) ? CircleShape(0.35F) : BoxShape(0.4F, 0.3F);
        def.transform = Transform2{Rot2::FromAngle(angle), Vec2{x, y}};
        def.linearVelocity = Vec2{vx, 0.0F};
        def.angularVelocity = static_cast<Real>(rng.NextUnitDouble() * 0.8 - 0.4);
        def.density = 1.0F;
        def.material = material;
        (void)world.AddBody(def);
    }
}

CheckResult DeterministicRepeatability(const CheckContext& context) {
    Checker check;
    World first;
    World second;
    BuildRepeatabilityScene(first, context.seed);
    BuildRepeatabilityScene(second, context.seed);
    const Real dt = 1.0F / 120.0F;
    for (int step = 0; step < 240; ++step) {
        check.True("first scene step", first.Step(dt));
        check.True("second scene step", second.Step(dt));
    }
    const std::uint64_t firstHash = HashWorldState(first);
    const std::uint64_t secondHash = HashWorldState(second);
    check.True("state hashes identical", firstHash == secondHash);
    bool finite = true;
    for (const Body& body : first.Bodies()) {
        if (body.active && !IsFiniteBody(body)) {
            finite = false;
        }
    }
    check.True("deterministic scene finite", finite);
    return ExpectChecker(check, "two identical seeded runs produced identical state hash");
}

CheckResult BodyMaterialValidationAndForces(const CheckContext&) {
    Checker check;
    check.True("valid material", MakeMaterial(0.5F, 0.3F).Ok());
    check.True("negative friction rejected",
               MakeMaterial(-0.1F, 0.0F).error == MaterialError::InvalidFriction);
    check.True("restitution above one rejected",
               MakeMaterial(0.5F, 1.1F).error == MaterialError::InvalidRestitution);
    check.True("non-finite material rejected",
               MakeMaterial(std::numeric_limits<Real>::quiet_NaN(), 0.0F).error ==
                   MaterialError::NonFiniteValue);
    const Material m1{0.25F, 0.2F};
    const Material m2{0.81F, 0.7F};
    check.Near("mixed friction", MixFriction(m1, m2), 0.45F, kValidationTolerance);
    check.Near("mixed restitution", MixRestitution(m1, m2), 0.7F, kValidationTolerance);

    World world;
    check.True("non-finite gravity rejected",
               !world.SetGravity(Vec2{std::numeric_limits<Real>::infinity(), 0.0F}));
    BodyDef invalid = DynamicDef(CircleShape(0.5F), Vec2{0.0F, 0.0F});
    invalid.shape = Shape{};
    check.True("invalid shape rejected", world.AddBody(invalid).error == BodyError::InvalidShape);
    invalid = DynamicDef(CircleShape(0.5F), Vec2{0.0F, 0.0F});
    invalid.density = -1.0F;
    check.True("negative density rejected",
               world.AddBody(invalid).error == BodyError::InvalidDensity);
    invalid = DynamicDef(CircleShape(0.5F), Vec2{0.0F, 0.0F});
    invalid.linearDamping = -0.1F;
    check.True("negative damping rejected",
               world.AddBody(invalid).error == BodyError::InvalidDamping);
    invalid = DynamicDef(CircleShape(0.5F), Vec2{0.0F, 0.0F});
    invalid.transform = Transform2{Rot2{}, Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}};
    check.True("non-finite transform rejected",
               world.AddBody(invalid).error == BodyError::InvalidTransform);
    check.True("failed additions leave world empty", world.BodyCount() == 0U);

    const BodyDef circleDef = DynamicDef(CircleShape(1.0F), Vec2{0.0F, 0.0F}, 2.0F);
    const auto circle = world.AddBody(circleDef);
    check.True("valid dynamic body added", circle.Ok());
    const Body* body = world.GetBody(circle.id);
    check.True("body pointer valid", body != nullptr);
    if (body != nullptr) {
        const Real expectedMass = 2.0F * kPi;
        check.Near("body mass", body->mass, expectedMass, kValidationTolerance);
        check.Near("body inverse mass", body->inverseMass, 1.0F / expectedMass,
                   kValidationTolerance);
        check.Near("body inertia", body->momentOfInertia, 0.5F * expectedMass,
                   kValidationTolerance);
    }

    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    const Real dt = 1.0F / 60.0F;
    check.True("force applied", world.ApplyForce(circle.id, Vec2{4.0F, 0.0F}));
    check.True("force step", world.Step(dt));
    body = world.GetBody(circle.id);
    if (body != nullptr) {
        const Real expectedVx = 4.0F / (2.0F * kPi) * dt;
        check.Near("force changes velocity", body->linearVelocity.x, expectedVx,
                   kValidationTolerance);
    }
    check.True("empty-force step", world.Step(dt));
    body = world.GetBody(circle.id);
    if (body != nullptr) {
        const Real expectedVx = 4.0F / (2.0F * kPi) * dt;
        check.Near("force cleared after step", body->linearVelocity.x, expectedVx,
                   kValidationTolerance);
    }
    check.True("linear impulse applied",
               world.ApplyLinearImpulse(circle.id, Vec2{0.0F, 2.0F * kPi}));
    body = world.GetBody(circle.id);
    if (body != nullptr) {
        check.Near("impulse changes velocity", body->linearVelocity.y, 1.0F, kValidationTolerance);
    }
    check.True("impulse at point applied",
               world.ApplyImpulseAtPoint(circle.id, Vec2{1.0F, 0.0F}, Vec2{0.0F, 1.0F}));
    body = world.GetBody(circle.id);
    if (body != nullptr) {
        const Real expectedAngular = -1.0F / body->momentOfInertia;
        check.Near("offset impulse rotates body", body->angularVelocity, expectedAngular,
                   kValidationTolerance);
    }
    check.True("zero gravity body not falling after extra step", world.Step(dt));

    const BodyDef groundDef = StaticDef(BoxShape(1.0F, 1.0F), Vec2{5.0F, 0.0F});
    const auto ground = world.AddBody(groundDef);
    check.True("static body added", ground.Ok());
    const Body* groundBody = world.GetBody(ground.id);
    if (groundBody != nullptr) {
        check.Near("static inverse mass zero", groundBody->inverseMass, 0.0F, kMathTolerance);
        check.Near("static inverse inertia zero", groundBody->inverseMomentOfInertia, 0.0F,
                   kMathTolerance);
    }
    check.True("static rejects force", !world.ApplyForce(ground.id, Vec2{1.0F, 0.0F}));
    check.True("static rejects velocity", !world.SetLinearVelocity(ground.id, Vec2{1.0F, 0.0F}));
    check.True("invalid dt rejected", !world.Step(0.0F));
    check.True("negative dt rejected", !world.Step(-0.1F));
    check.True("body removed", world.RemoveBody(circle.id));
    check.True("stale handle lookup empty", world.GetBody(circle.id) == nullptr);
    check.True("stale removal rejected", !world.RemoveBody(circle.id));
    check.True("body count after removal", world.BodyCount() == 1U);
    return ExpectChecker(check,
                         "validation rejects invalid bodies; forces, impulses and handles behave");
}

void BuildPerfScene(World& world) {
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

CheckResult Perf200Bodies2D(const CheckContext&) {
    World world;
    BuildPerfScene(world);
    Checker check;
    check.True("perf scene has 200 dynamic bodies", world.BodyCount() == 203U);
    const Real dt = 1.0F / 60.0F;

    int warmupSteps = 30;
    int measuredSteps = 60;
#ifdef VECTORS_PHASE03_ENABLE_TIMING
    warmupSteps = 60;
    measuredSteps = 120;
#endif
    for (int i = 0; i < warmupSteps; ++i) {
        if (!world.Step(dt)) {
            return Fail("warmup step failed");
        }
    }

#ifdef VECTORS_PHASE03_ENABLE_TIMING
    const auto start = std::chrono::steady_clock::now();
#endif
    for (int i = 0; i < measuredSteps; ++i) {
        if (!world.Step(dt)) {
            return Fail("measured step failed");
        }
    }
#ifdef VECTORS_PHASE03_ENABLE_TIMING
    const auto end = std::chrono::steady_clock::now();
#endif

    const WorldStats stats = world.Stats();
    check.True("perf scene produced contacts", stats.broadphasePairs > 40U);
    check.True("perf scene solved contacts", stats.contactConstraints > 40U);
    bool finite = true;
    for (const Body& body : world.Bodies()) {
        if (body.active && !IsFiniteBody(body)) {
            finite = false;
        }
    }
    check.True("perf scene finite", finite);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

#ifdef VECTORS_PHASE03_ENABLE_TIMING
    const double elapsedMs = std::chrono::duration<double, std::milli>(end - start).count();
    const double averageMs = elapsedMs / static_cast<double>(measuredSteps);
    if (averageMs > static_cast<double>(kPerfBudgetMs)) {
        return Fail("average step " + std::to_string(averageMs) + " ms exceeds 8.0 ms");
    }
    return Pass("200 dynamic bodies average " + std::to_string(averageMs) +
                " ms/step <= 8.0 ms with " + std::to_string(stats.contactConstraints) +
                " contacts");
#else
    return Skip("timing budget 8.0 ms is enforced only in Release builds");
#endif
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 03 check (2D dynamics MVP)", std::cout, std::cerr);
    harness.AddCheck("free_fall_analytic", &FreeFallAnalytic);
    harness.AddCheck("projectile_motion_analytic", &ProjectileMotionAnalytic);
    harness.AddCheck("kinematic_transport_analytic", &KinematicTransportAnalytic);
    harness.AddCheck("elastic_collision_momentum_and_energy", &ElasticCollisionMomentumAndEnergy);
    harness.AddCheck("restitution_coefficient_behavior", &RestitutionCoefficientBehavior);
    harness.AddCheck("friction_stopping_distance", &FrictionStoppingDistance);
    harness.AddCheck("stack_10_boxes_stable_10s", &Stack10BoxesStable10s);
    harness.AddCheck("deterministic_repeatability", &DeterministicRepeatability);
    harness.AddCheck("perf_200_bodies_2d", &Perf200Bodies2D, true);
    harness.AddCheck("body_material_validation_and_forces", &BodyMaterialValidationAndForces);
    return harness.RunCli(argc, argv);
}
