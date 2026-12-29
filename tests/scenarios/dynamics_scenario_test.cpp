#include <catch2/catch_test_macros.hpp>

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <utility>

#include <vectors/collision/shapes.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/dynamics/material.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/world.hpp>

#include "deterministic_rng.hpp"
#include "near.hpp"

namespace {

using vectors::Body;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::kPi;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::Material;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::WorldStats;
using vectors::examples::DeterministicRng;
using vectors::tests::Near;

// Tolerances for analytic trajectories and conservation laws.
// Semi-implicit Euler accumulates O(g * dt * t) position error; at dt = 1/240 s
// and t = 1 s this is about 4 cm for g = 9.81 m/s^2.
constexpr Real kFreeFallAnalyticTolerance = 0.04F;
constexpr Real kProjectileAnalyticTolerance = 0.05F;
constexpr Real kSemiImplicitTolerance = 1.0e-3F;
constexpr Real kVelocityTolerance = 2.0e-2F;
constexpr Real kMomentumTolerance = 2.0e-3F;
constexpr Real kEnergyTolerance = 5.0e-3F;
constexpr Real kFrictionDistanceTolerance = 0.02F;
constexpr Real kFrictionStopSpeed = 0.02F;
constexpr Real kCollisionChangeThreshold = 1.0e-3F;
constexpr Real kStackPenetrationTolerance = 0.02F;
constexpr Real kStackDriftTolerance = 0.05F;
constexpr Real kStackVelocityTolerance = 0.05F;
constexpr Real kStackHeightTolerance = 0.05F;
constexpr Real kAnalysisDt = 1.0F / 240.0F;
constexpr Real kStackDt = 1.0F / 60.0F;

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

BodyDef DynamicCircle(Real radius, const Vec2& position, Real density = 1.0F) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = CircleShape(radius);
    def.transform = Transform2{Rot2{}, position};
    def.density = density;
    return def;
}

BodyDef StaticBox(Real halfWidth, Real halfHeight, const Vec2& position) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = BoxShape(halfWidth, halfHeight);
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    return def;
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

struct TwoBodyEncounter {
    BodyId a{};
    BodyId b{};
    Vec2 beforeAVelocity{};
    Vec2 beforeBVelocity{};
    Vec2 afterAVelocity{};
    Vec2 afterBVelocity{};
    bool collided = false;
};

TwoBodyEncounter SimulateEncounter(const BodyDef& defA, const BodyDef& defB, Real dt,
                                   int maxSteps) {
    TwoBodyEncounter encounter{};
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    encounter.a = world.AddBody(defA).id;
    encounter.b = world.AddBody(defB).id;
    encounter.beforeAVelocity = defA.linearVelocity;
    encounter.beforeBVelocity = defB.linearVelocity;

    for (int step = 0; step < maxSteps; ++step) {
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

void BuildDeterminismScene(World& world, std::uint64_t seed) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.2F;

    BodyDef ground = StaticBox(9.0F, 0.5F, Vec2{0.0F, 0.0F});
    ground.material = material;
    (void)world.AddBody(ground);
    BodyDef leftWall = StaticBox(0.5F, 4.0F, Vec2{-9.5F, 4.0F});
    leftWall.material = material;
    (void)world.AddBody(leftWall);
    BodyDef rightWall = StaticBox(0.5F, 4.0F, Vec2{9.5F, 4.0F});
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

} // namespace

TEST_CASE("free fall follows semi-implicit Euler and approximates the analytic solution",
          "[scenarios][dynamics]") {
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    const auto added = world.AddBody(DynamicCircle(0.5F, Vec2{0.0F, 10.0F}));
    REQUIRE(added.Ok());

    const int steps = 240;
    for (int i = 0; i < steps; ++i) {
        REQUIRE(world.Step(kAnalysisDt));
    }
    const Body* body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    const Real t = kAnalysisDt * static_cast<Real>(steps);
    const Real g = -9.81F;
    const Real analyticY = 10.0F + 0.5F * g * t * t;
    const Real semiImplicitY =
        10.0F + g * kAnalysisDt * kAnalysisDt *
                    (static_cast<Real>(steps) * static_cast<Real>(steps + 1) * 0.5F);

    REQUIRE(Near(body->transform.Translation().y, analyticY, kFreeFallAnalyticTolerance));
    REQUIRE(Near(body->transform.Translation().y, semiImplicitY, kSemiImplicitTolerance));
    REQUIRE(Near(body->transform.Translation().x, 0.0F, kVelocityTolerance));
    REQUIRE(Near(body->linearVelocity.y, g * t, kVelocityTolerance));
    REQUIRE(IsFiniteBody(*body));
}

TEST_CASE("projectile motion matches analytic apex and range", "[scenarios][dynamics]") {
    World world;
    const auto added = world.AddBody(DynamicCircle(0.25F, Vec2{0.0F, 0.0F}));
    REQUIRE(added.Ok());

    // Set the initial velocity through the public API.
    REQUIRE(world.SetLinearVelocity(added.id, Vec2{6.0F, 8.0F}));

    Real apex = 0.0F;
    Real landingX = 0.0F;
    bool landed = false;
    const int steps = 480;
    for (int i = 0; i < steps; ++i) {
        REQUIRE(world.Step(kAnalysisDt));
        const Body* body = world.GetBody(added.id);
        REQUIRE(body != nullptr);
        const Vec2 position = body->transform.Translation();
        if (position.y > apex) {
            apex = position.y;
        }
        if (!landed && i > 0 && position.y <= 0.0F) {
            landed = true;
            landingX = position.x;
        }
        REQUIRE(IsFiniteBody(*body));
    }

    const Real speedX = 6.0F;
    const Real speedY = 8.0F;
    const Real gravity = 9.81F;
    const Real analyticApex = speedY * speedY / (2.0F * gravity);
    const Real analyticRange = speedX * 2.0F * speedY / gravity;
    REQUIRE(landed);
    REQUIRE(Near(apex, analyticApex, kProjectileAnalyticTolerance));
    REQUIRE(Near(landingX, analyticRange, kProjectileAnalyticTolerance));
}

TEST_CASE("elastic head-on collisions conserve momentum and kinetic energy",
          "[scenarios][dynamics]") {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 1.0F;

    BodyDef defA = DynamicCircle(0.5F, Vec2{-1.0F, 0.0F});
    defA.material = material;
    defA.linearVelocity = Vec2{2.0F, 0.0F};
    BodyDef defB = DynamicCircle(0.5F, Vec2{1.0F, 0.0F});
    defB.material = material;
    defB.linearVelocity = Vec2{-2.0F, 0.0F};

    const TwoBodyEncounter equal = SimulateEncounter(defA, defB, kAnalysisDt, 240);
    REQUIRE(equal.collided);
    const Real mass = kPi * 0.25F;
    const Real momentumBefore = mass * (equal.beforeAVelocity.x + equal.beforeBVelocity.x);
    const Real momentumAfter = mass * (equal.afterAVelocity.x + equal.afterBVelocity.x);
    const Real energyBefore =
        0.5F * mass *
        (equal.beforeAVelocity.LengthSquared() + equal.beforeBVelocity.LengthSquared());
    const Real energyAfter =
        0.5F * mass * (equal.afterAVelocity.LengthSquared() + equal.afterBVelocity.LengthSquared());
    REQUIRE(Near(momentumAfter, momentumBefore, kMomentumTolerance));
    REQUIRE(Near(energyAfter, energyBefore, kEnergyTolerance));
    REQUIRE(Near(equal.afterAVelocity.x, -2.0F, kVelocityTolerance));
    REQUIRE(Near(equal.afterBVelocity.x, 2.0F, kVelocityTolerance));
    REQUIRE(Near(equal.afterAVelocity.y, 0.0F, kVelocityTolerance));

    // Unequal masses: radius 0.5 (mass = m) versus radius 1.0 (mass = 4m).
    BodyDef light = DynamicCircle(0.5F, Vec2{-1.2F, 0.0F});
    light.material = material;
    light.linearVelocity = Vec2{3.0F, 0.0F};
    BodyDef heavy = DynamicCircle(1.0F, Vec2{1.2F, 0.0F});
    heavy.material = material;
    heavy.linearVelocity = Vec2{-1.0F, 0.0F};

    const TwoBodyEncounter unequal = SimulateEncounter(light, heavy, kAnalysisDt, 480);
    REQUIRE(unequal.collided);
    const Real lightMass = kPi * 0.25F;
    const Real heavyMass = kPi * 1.0F;
    const Real beforeMomentum =
        lightMass * unequal.beforeAVelocity.x + heavyMass * unequal.beforeBVelocity.x;
    const Real afterMomentum =
        lightMass * unequal.afterAVelocity.x + heavyMass * unequal.afterBVelocity.x;
    const Real beforeEnergy = 0.5F * lightMass * unequal.beforeAVelocity.LengthSquared() +
                              0.5F * heavyMass * unequal.beforeBVelocity.LengthSquared();
    const Real afterEnergy = 0.5F * lightMass * unequal.afterAVelocity.LengthSquared() +
                             0.5F * heavyMass * unequal.afterBVelocity.LengthSquared();
    REQUIRE(Near(afterMomentum, beforeMomentum, kMomentumTolerance));
    REQUIRE(Near(afterEnergy, beforeEnergy, kEnergyTolerance));
    const Real approach = unequal.beforeBVelocity.x - unequal.beforeAVelocity.x;
    const Real separation = unequal.afterBVelocity.x - unequal.afterAVelocity.x;
    REQUIRE(Near(separation, -approach, kVelocityTolerance));
}

TEST_CASE("restitution sets the separation speed and respects the velocity threshold",
          "[scenarios][dynamics]") {
    const std::array<Real, 3> coefficients = {0.0F, 0.5F, 0.85F};
    for (const Real e : coefficients) {
        Material material{};
        material.friction = 0.0F;
        material.restitution = e;
        BodyDef defA = DynamicCircle(0.5F, Vec2{-1.0F, 0.0F});
        defA.material = material;
        defA.linearVelocity = Vec2{3.0F, 0.0F};
        BodyDef defB = DynamicCircle(0.5F, Vec2{1.0F, 0.0F});
        defB.material = material;
        defB.linearVelocity = Vec2{-3.0F, 0.0F};

        const TwoBodyEncounter encounter = SimulateEncounter(defA, defB, kAnalysisDt, 240);
        REQUIRE(encounter.collided);
        const Real approach = encounter.beforeBVelocity.x - encounter.beforeAVelocity.x;
        const Real separation = encounter.afterBVelocity.x - encounter.afterAVelocity.x;
        REQUIRE(Near(separation, -e * approach, kVelocityTolerance));
        REQUIRE(Near(encounter.afterAVelocity.x + encounter.afterBVelocity.x,
                     encounter.beforeAVelocity.x + encounter.beforeBVelocity.x,
                     kMomentumTolerance));
    }

    // Below the restitution velocity threshold a perfectly elastic pair must
    // behave inelastically while still conserving momentum.
    Material material{};
    material.friction = 0.0F;
    material.restitution = 1.0F;
    BodyDef defA = DynamicCircle(0.5F, Vec2{-1.0F, 0.0F});
    defA.material = material;
    defA.linearVelocity = Vec2{0.3F, 0.0F};
    BodyDef defB = DynamicCircle(0.5F, Vec2{1.0F, 0.0F});
    defB.material = material;
    defB.linearVelocity = Vec2{-0.3F, 0.0F};

    const TwoBodyEncounter slow = SimulateEncounter(defA, defB, kAnalysisDt, 1200);
    REQUIRE(slow.collided);
    REQUIRE(Near(slow.afterBVelocity.x - slow.afterAVelocity.x, 0.0F, kVelocityTolerance));
    REQUIRE(Near(slow.afterAVelocity.x + slow.afterBVelocity.x, 0.0F, kMomentumTolerance));
}

TEST_CASE("Coulomb friction reproduces the analytic stopping distance", "[scenarios][dynamics]") {
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;
    const Real friction = material.friction;

    BodyDef ground = StaticBox(12.0F, 0.5F, Vec2{0.0F, 0.0F});
    ground.material = material;
    REQUIRE(world.AddBody(ground).Ok());

    BodyDef slider;
    slider.type = BodyType::Dynamic;
    slider.shape = BoxShape(0.5F, 0.5F);
    slider.transform = Transform2{Rot2{}, Vec2{0.0F, 1.0F}};
    slider.density = 1.0F;
    slider.material = material;
    slider.linearVelocity = Vec2{2.0F, 0.0F};
    const auto added = world.AddBody(slider);
    REQUIRE(added.Ok());

    bool stopped = false;
    for (int step = 0; step < 720; ++step) {
        REQUIRE(world.Step(kAnalysisDt));
        const Body* body = world.GetBody(added.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        if (body->linearVelocity.x <= kFrictionStopSpeed) {
            stopped = true;
            break;
        }
    }
    REQUIRE(stopped);

    const Body* body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    const Real expectedDistance = 2.0F * 2.0F / (2.0F * friction * 9.81F);
    REQUIRE(Near(body->transform.Translation().x, expectedDistance, kFrictionDistanceTolerance));
    REQUIRE(Near(body->linearVelocity.x, 0.0F, kVelocityTolerance));
    REQUIRE(Near(body->linearVelocity.y, 0.0F, kVelocityTolerance));
}

TEST_CASE("ten-box stack remains stable for ten simulated seconds", "[scenarios][dynamics]") {
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;

    BodyDef ground = StaticBox(10.0F, 0.5F, Vec2{0.0F, 0.0F});
    ground.material = material;
    REQUIRE(world.AddBody(ground).Ok());

    std::array<BodyId, 10> boxes{};
    for (int i = 0; i < 10; ++i) {
        BodyDef def = DynamicCircle(0.5F, Vec2{0.0F, 0.0F});
        def.shape = BoxShape(0.5F, 0.5F);
        def.transform = Transform2{Rot2{}, Vec2{0.0F, 1.0F + static_cast<Real>(i)}};
        def.material = material;
        const auto added = world.AddBody(def);
        REQUIRE(added.Ok());
        boxes[static_cast<std::size_t>(i)] = added.id;
    }

    const int steps = 600;
    for (int step = 0; step < steps; ++step) {
        REQUIRE(world.Step(kStackDt));
    }

    // Phase 4 lets settled islands sleep; wake once so the penetration and
    // counter assertions inspect a solved active step of the same stack.
    if (world.Stats().sleepingBodies > 0U) {
        REQUIRE(world.SetBodyAwake(boxes[0], true));
        REQUIRE(world.Step(kStackDt));
    }

    Real maxPenetration = 0.0F;
    for (const auto& contact : world.Contacts()) {
        for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
            if (contact.manifold.points[i].penetration > maxPenetration) {
                maxPenetration = contact.manifold.points[i].penetration;
            }
        }
    }
    REQUIRE(maxPenetration <= kStackPenetrationTolerance);

    Real maxVelocity = 0.0F;
    for (const BodyId id : boxes) {
        const Body* body = world.GetBody(id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        const Real speed = body->linearVelocity.Length();
        if (speed > maxVelocity) {
            maxVelocity = speed;
        }
        REQUIRE(std::fabs(body->transform.Translation().x) <= kStackDriftTolerance);
    }
    REQUIRE(maxVelocity <= kStackVelocityTolerance);

    const Body* top = world.GetBody(boxes[9]);
    REQUIRE(top != nullptr);
    REQUIRE(Near(top->transform.Translation().y, 10.0F, kStackHeightTolerance));

    const WorldStats stats = world.Stats();
    REQUIRE(stats.contactConstraints >= 11U);
    REQUIRE(stats.solvedContactConstraints == stats.contactConstraints);
    REQUIRE(stats.solverIterations > 0U);
}

TEST_CASE("seeded scenes replay deterministically", "[scenarios][dynamics]") {
    constexpr std::uint64_t kSeed = 0xD37E2211C0FFEEULL;
    World first;
    World second;
    BuildDeterminismScene(first, kSeed);
    BuildDeterminismScene(second, kSeed);

    for (int step = 0; step < 240; ++step) {
        REQUIRE(first.Step(1.0F / 120.0F));
        REQUIRE(second.Step(1.0F / 120.0F));
    }

    const std::uint64_t firstHash = HashWorldState(first);
    const std::uint64_t secondHash = HashWorldState(second);
    REQUIRE(firstHash == secondHash);
    for (const Body& body : first.Bodies()) {
        if (body.active) {
            REQUIRE(IsFiniteBody(body));
        }
    }
}
