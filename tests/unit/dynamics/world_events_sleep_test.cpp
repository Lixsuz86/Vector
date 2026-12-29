#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <vectors/collision/collision_filter.hpp>
#include <vectors/collision/shapes.hpp>
#include <vectors/constraints/joints.hpp>
#include <vectors/core/ids.hpp>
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
using vectors::BodyId;
using vectors::BodyType;
using vectors::CollisionFilter;
using vectors::ContactEvent;
using vectors::ContactEventType;
using vectors::DistanceJointDef;
using vectors::kAngularSleepTolerance;
using vectors::kLinearSleepTolerance;
using vectors::kPositionTolerance;
using vectors::kTimeToSleep;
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
using vectors::tests::Near;

constexpr Real kFrameDt = 1.0F / 60.0F;
constexpr Real kSmallTolerance = 1.0e-5F;
constexpr Real kTrajectoryTolerance = 0.01F;
constexpr Real kVelocityTolerance = 1.0e-3F;
constexpr int kStackMaxSettleSteps = 600;
constexpr int kSleepMarginSteps = 40;

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

BodyDef StaticBox(const Vec2& position, Real halfWidth, Real halfHeight) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = BoxShape(halfWidth, halfHeight);
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    return def;
}

BodyDef KinematicBox(const Vec2& position, Real halfWidth, Real halfHeight) {
    BodyDef def = StaticBox(position, halfWidth, halfHeight);
    def.type = BodyType::Kinematic;
    return def;
}

BodyDef DynamicBox(const Vec2& position, Real halfWidth, Real halfHeight) {
    BodyDef def = StaticBox(position, halfWidth, halfHeight);
    def.type = BodyType::Dynamic;
    return def;
}

BodyDef DynamicCircle(const Vec2& position, Real radius) {
    BodyDef def = DynamicBox(position, radius, radius);
    def.shape = CircleShape(radius);
    return def;
}

Material FrictionlessMaterial() {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;
    return material;
}

bool BuildSleepingStack(World& world, BodyId& ground, BodyId& bottom, BodyId& top) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;
    BodyDef groundDef = StaticBox(Vec2{0.0F, 0.0F}, 5.0F, 0.5F);
    groundDef.material = material;
    BodyDef bottomDef = DynamicBox(Vec2{0.0F, 1.0F}, 0.5F, 0.5F);
    bottomDef.material = material;
    BodyDef topDef = DynamicBox(Vec2{0.0F, 2.0F}, 0.5F, 0.5F);
    topDef.material = material;
    const auto groundAdded = world.AddBody(groundDef);
    const auto bottomAdded = world.AddBody(bottomDef);
    const auto topAdded = world.AddBody(topDef);
    ground = groundAdded.id;
    bottom = bottomAdded.id;
    top = topAdded.id;
    return groundAdded.Ok() && bottomAdded.Ok() && topAdded.Ok();
}

bool SettleUntilSleeping(World& world, std::uint32_t expectedSleepingBodies) {
    for (int step = 0; step < kStackMaxSettleSteps; ++step) {
        if (!world.Step(kFrameDt)) {
            return false;
        }
        if (world.Stats().sleepingBodies == expectedSleepingBodies) {
            return true;
        }
    }
    return false;
}

bool HasEvent(const World& world, ContactEventType type, BodyId bodyA, BodyId bodyB,
              bool isSensor) {
    for (const ContactEvent& event : world.ContactEvents()) {
        if (event.type == type && event.bodyA == bodyA && event.bodyB == bodyB &&
            event.isSensor == isSensor) {
            return true;
        }
    }
    return false;
}

} // namespace

TEST_CASE("contact begin and end events are emitted once in deterministic pair order",
          "[dynamics][events]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));

    const auto lowerStatic = world.AddBody(StaticBox(Vec2{0.0F, 0.0F}, 1.0F, 1.0F));
    const auto upperStatic = world.AddBody(StaticBox(Vec2{0.0F, 10.0F}, 1.0F, 1.0F));
    BodyDef lowerMoverDef = KinematicBox(Vec2{-3.0F, 0.0F}, 0.25F, 0.25F);
    lowerMoverDef.linearVelocity = Vec2{2.0F, 0.0F};
    const auto lowerMover = world.AddBody(lowerMoverDef);
    BodyDef upperMoverDef = KinematicBox(Vec2{-3.0F, 10.0F}, 0.25F, 0.25F);
    upperMoverDef.linearVelocity = Vec2{2.0F, 0.0F};
    const auto upperMover = world.AddBody(upperMoverDef);
    REQUIRE(lowerStatic.Ok());
    REQUIRE(upperStatic.Ok());
    REQUIRE(lowerMover.Ok());
    REQUIRE(upperMover.Ok());

    int lowerBegin = 0;
    int lowerEnd = 0;
    int upperBegin = 0;
    int upperEnd = 0;
    bool orderViolation = false;
    bool flagViolation = false;
    bool pairOrderViolation = false;
    bool seenLowerBegin = false;
    bool seenLowerEnd = false;
    bool seenUpperBegin = false;
    bool seenUpperEnd = false;

    for (int step = 0; step < 180; ++step) {
        REQUIRE(world.Step(kFrameDt));
        const auto events = world.ContactEvents();
        std::uint32_t previousA = 0U;
        std::uint32_t previousB = 0U;
        for (std::size_t i = 0U; i < events.size(); ++i) {
            const ContactEvent& event = events[i];
            if (event.isSensor) {
                flagViolation = true;
            }
            if (event.bodyA.Index() >= event.bodyB.Index()) {
                pairOrderViolation = true;
            }
            if (i > 0U && (event.bodyA.Index() < previousA || (event.bodyA.Index() == previousA &&
                                                               event.bodyB.Index() <= previousB))) {
                pairOrderViolation = true;
            }
            previousA = event.bodyA.Index();
            previousB = event.bodyB.Index();

            const bool lowerPair = event.bodyA == lowerStatic.id && event.bodyB == lowerMover.id;
            const bool upperPair = event.bodyA == upperStatic.id && event.bodyB == upperMover.id;
            if (!lowerPair && !upperPair) {
                pairOrderViolation = true;
                continue;
            }
            if (lowerPair) {
                if (event.type == ContactEventType::Begin) {
                    if (seenLowerBegin || seenLowerEnd) {
                        orderViolation = true;
                    }
                    seenLowerBegin = true;
                    ++lowerBegin;
                } else {
                    if (!seenLowerBegin || seenLowerEnd) {
                        orderViolation = true;
                    }
                    seenLowerEnd = true;
                    ++lowerEnd;
                }
            } else {
                if (event.type == ContactEventType::Begin) {
                    if (seenUpperBegin || seenUpperEnd) {
                        orderViolation = true;
                    }
                    seenUpperBegin = true;
                    ++upperBegin;
                } else {
                    if (!seenUpperBegin || seenUpperEnd) {
                        orderViolation = true;
                    }
                    seenUpperEnd = true;
                    ++upperEnd;
                }
            }
        }
        if (lowerEnd > 0 || upperEnd > 0) {
            // The movers are kinematic, so they keep moving away after overlap.
            const auto* lowerBody = world.GetBody(lowerMover.id);
            REQUIRE(lowerBody != nullptr);
            REQUIRE(Near(lowerBody->linearVelocity.x, 2.0F, kVelocityTolerance));
        }
    }

    REQUIRE(lowerBegin == 1);
    REQUIRE(lowerEnd == 1);
    REQUIRE(upperBegin == 1);
    REQUIRE(upperEnd == 1);
    REQUIRE_FALSE(orderViolation);
    REQUIRE_FALSE(flagViolation);
    REQUIRE_FALSE(pairOrderViolation);
}

TEST_CASE("separated pairs emit end after earlier touching pairs", "[dynamics][events]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto fixed = world.AddBody(StaticBox(Vec2{0.0F, 0.0F}, 1.0F, 1.0F));
    const auto mover = world.AddBody(KinematicBox(Vec2{0.0F, 0.0F}, 0.5F, 0.5F));
    REQUIRE(fixed.Ok());
    REQUIRE(mover.Ok());
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.ContactEvents().size() == 1U);
    REQUIRE(HasEvent(world, ContactEventType::Begin, fixed.id, mover.id, false));

    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.ContactEvents().empty());
    REQUIRE(world.Contacts().size() == 1U);

    REQUIRE(world.SetTransform(mover.id, Transform2{Rot2{}, Vec2{5.0F, 0.0F}}));
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.ContactEvents().size() == 1U);
    REQUIRE(HasEvent(world, ContactEventType::End, fixed.id, mover.id, false));
    REQUIRE(world.Contacts().empty());

    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.ContactEvents().empty());
}

TEST_CASE("sensor overlaps emit begin and end once without physical response",
          "[dynamics][events][sensor]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    BodyDef sensorDef = StaticBox(Vec2{0.0F, 0.0F}, 1.0F, 1.0F);
    sensorDef.isSensor = true;
    const auto sensor = world.AddBody(sensorDef);
    BodyDef moverDef = DynamicCircle(Vec2{-2.5F, 0.0F}, 0.25F);
    moverDef.linearVelocity = Vec2{2.0F, 0.0F};
    moverDef.material = FrictionlessMaterial();
    const auto mover = world.AddBody(moverDef);
    REQUIRE(sensor.Ok());
    REQUIRE(mover.Ok());

    const BodyId expectedA = sensor.id.Index() < mover.id.Index() ? sensor.id : mover.id;
    const BodyId expectedB = sensor.id.Index() < mover.id.Index() ? mover.id : sensor.id;

    int beginCount = 0;
    int endCount = 0;
    int beginStep = -1;
    int endStep = -1;
    bool sensorFlagOk = true;
    bool pairOk = true;
    bool contactsAlwaysEmpty = true;
    bool constraintsAlwaysZero = true;
    bool finiteMotion = true;
    const int steps = 200;

    for (int step = 0; step < steps; ++step) {
        REQUIRE(world.Step(kFrameDt));
        if (!world.Contacts().empty()) {
            contactsAlwaysEmpty = false;
        }
        const WorldStats stats = world.Stats();
        if (stats.contactConstraints != 0U || stats.solvedContactConstraints != 0U) {
            constraintsAlwaysZero = false;
        }
        if (stats.awakeBodies != 1U || stats.sleepingBodies != 0U) {
            finiteMotion = false;
        }
        for (const ContactEvent& event : world.ContactEvents()) {
            if (!event.isSensor) {
                sensorFlagOk = false;
            }
            if (event.bodyA != expectedA || event.bodyB != expectedB) {
                pairOk = false;
            }
            if (event.type == ContactEventType::Begin) {
                ++beginCount;
                beginStep = step;
                if (endCount > 0) {
                    pairOk = false;
                }
            } else {
                ++endCount;
                endStep = step;
            }
        }
        const Body* moverBody = world.GetBody(mover.id);
        if (moverBody == nullptr) {
            finiteMotion = false;
            break;
        }
        const Real elapsed = kFrameDt * static_cast<Real>(step + 1);
        if (!Near(moverBody->transform.Translation().x, -2.5F + 2.0F * elapsed,
                  kTrajectoryTolerance) ||
            !Near(moverBody->transform.Translation().y, 0.0F, kTrajectoryTolerance)) {
            finiteMotion = false;
        }
        if (!Near(moverBody->linearVelocity.x, 2.0F, kVelocityTolerance) ||
            !Near(moverBody->linearVelocity.y, 0.0F, kVelocityTolerance)) {
            finiteMotion = false;
        }
    }

    REQUIRE(beginCount == 1);
    REQUIRE(endCount == 1);
    REQUIRE(beginStep >= 0);
    REQUIRE(endStep > beginStep);
    REQUIRE(sensorFlagOk);
    REQUIRE(pairOk);
    REQUIRE(contactsAlwaysEmpty);
    REQUIRE(constraintsAlwaysZero);
    REQUIRE(finiteMotion);
}

TEST_CASE("runtime sensor flag changes physical response and wakes the body",
          "[dynamics][events][sensor]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto fixed = world.AddBody(StaticBox(Vec2{0.0F, 0.0F}, 1.0F, 1.0F));
    const auto moving = world.AddBody(DynamicCircle(Vec2{1.1F, 0.0F}, 0.25F));
    REQUIRE(fixed.Ok());
    REQUIRE(moving.Ok());

    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().size() == 1U);
    REQUIRE(HasEvent(world, ContactEventType::Begin, fixed.id, moving.id, false));

    REQUIRE_FALSE(world.SetSensor(BodyId{}, true));
    REQUIRE(world.SetSensor(moving.id, true));
    const Body* body = world.GetBody(moving.id);
    REQUIRE(body != nullptr);
    REQUIRE(body->isSensor);
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().empty());
    REQUIRE(world.ContactEvents().empty());
    REQUIRE(world.Stats().contactConstraints == 0U);

    // Toggling the flag back off wakes a sleeping sensor body and resolves contacts.
    REQUIRE(world.SetBodyAwake(moving.id, false));
    REQUIRE(world.SetSensor(moving.id, false));
    body = world.GetBody(moving.id);
    REQUIRE(body != nullptr);
    REQUIRE_FALSE(body->isSensor);
    REQUIRE(body->awake);
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().size() == 1U);
    REQUIRE(world.Stats().contactConstraints == 1U);
    REQUIRE(world.RemoveBody(moving.id));
    REQUIRE_FALSE(world.SetSensor(moving.id, true));
}

TEST_CASE("sleeping scenes return early with zero solver work and keep previous contacts",
          "[dynamics][sleep]") {
    World world;
    BodyId ground{};
    BodyId bottom{};
    BodyId top{};
    REQUIRE(BuildSleepingStack(world, ground, bottom, top));
    REQUIRE(SettleUntilSleeping(world, 2U));

    REQUIRE(world.Step(kFrameDt));
    WorldStats stats = world.Stats();
    REQUIRE(stats.bodyCount == 3U);
    REQUIRE(stats.awakeBodies == 0U);
    REQUIRE(stats.sleepingBodies == 2U);
    REQUIRE(stats.broadphasePairs == 0U);
    REQUIRE(stats.narrowphasePairs == 0U);
    REQUIRE(stats.contactConstraints == 0U);
    REQUIRE(stats.solvedContactConstraints == 0U);
    REQUIRE(stats.solverIterations == 0U);
    REQUIRE(world.Contacts().empty());
    REQUIRE(world.ContactEvents().empty());

    const Body* bottomBody = world.GetBody(bottom);
    const Body* topBody = world.GetBody(top);
    REQUIRE(bottomBody != nullptr);
    REQUIRE(topBody != nullptr);
    REQUIRE_FALSE(bottomBody->awake);
    REQUIRE_FALSE(topBody->awake);
    REQUIRE(Near(bottomBody->linearVelocity.x, 0.0F, kSmallTolerance));
    REQUIRE(Near(bottomBody->linearVelocity.y, 0.0F, kSmallTolerance));
    REQUIRE(Near(bottomBody->angularVelocity, 0.0F, kSmallTolerance));
    REQUIRE(Near(topBody->linearVelocity.Length(), 0.0F, kSmallTolerance));

    // Moving the sleeping top box away wakes it and ends the preserved pair.
    REQUIRE(world.SetTransform(top, Transform2{Rot2{}, Vec2{0.0F, 6.0F}}));
    topBody = world.GetBody(top);
    REQUIRE(topBody != nullptr);
    REQUIRE(topBody->awake);
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.ContactEvents().size() == 1U);
    REQUIRE(HasEvent(world, ContactEventType::End, bottom, top, false));
}

TEST_CASE("world rejects invalid step dt without mutating state", "[dynamics][world]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto body = world.AddBody(DynamicBox(Vec2{0.0F, 0.0F}, 0.5F, 0.5F));
    REQUIRE(body.Ok());
    const Body* before = world.GetBody(body.id);
    REQUIRE(before != nullptr);
    REQUIRE(Near(before->linearVelocity.x, 0.0F, kSmallTolerance));
    REQUIRE(world.SetLinearVelocity(body.id, Vec2{1.0F, 0.0F}));
    REQUIRE(world.Step(kFrameDt));
    before = world.GetBody(body.id);
    REQUIRE(before != nullptr);
    const Vec2 positionBefore = before->transform.Translation();
    const Vec2 velocityBefore = before->linearVelocity;
    const WorldStats statsBefore = world.Stats();

    REQUIRE_FALSE(world.Step(0.0F));
    REQUIRE_FALSE(world.Step(-kFrameDt));
    REQUIRE_FALSE(world.Step(std::numeric_limits<Real>::quiet_NaN()));
    REQUIRE_FALSE(world.Step(std::numeric_limits<Real>::infinity()));

    const Body* after = world.GetBody(body.id);
    REQUIRE(after != nullptr);
    REQUIRE(Near(after->transform.Translation().x, positionBefore.x, kSmallTolerance));
    REQUIRE(Near(after->transform.Translation().y, positionBefore.y, kSmallTolerance));
    REQUIRE(Near(after->linearVelocity.x, velocityBefore.x, kSmallTolerance));
    REQUIRE(Near(after->linearVelocity.y, velocityBefore.y, kSmallTolerance));
    const WorldStats statsAfter = world.Stats();
    REQUIRE(statsAfter.bodyCount == statsBefore.bodyCount);
    REQUIRE(statsAfter.awakeBodies == statsBefore.awakeBodies);
    REQUIRE(statsAfter.sleepingBodies == statsBefore.sleepingBodies);
    REQUIRE(statsAfter.broadphasePairs == statsBefore.broadphasePairs);
    REQUIRE(statsAfter.narrowphasePairs == statsBefore.narrowphasePairs);
    REQUIRE(statsAfter.contactConstraints == statsBefore.contactConstraints);
    REQUIRE(statsAfter.solvedContactConstraints == statsBefore.solvedContactConstraints);
    REQUIRE(statsAfter.solverIterations == statsBefore.solverIterations);
}

TEST_CASE("accumulated forces and torques clear after a step while damping stays separate",
          "[dynamics][forces]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto body = world.AddBody(DynamicBox(Vec2{0.0F, 0.0F}, 0.5F, 0.5F));
    REQUIRE(body.Ok());
    const Body* state = world.GetBody(body.id);
    REQUIRE(state != nullptr);
    const Real mass = state->mass;
    const Real inverseMoment = state->inverseMomentOfInertia;
    REQUIRE(mass > 0.0F);
    REQUIRE(inverseMoment > 0.0F);

    REQUIRE(world.ApplyForce(body.id, Vec2{2.0F, 0.0F}));
    REQUIRE(world.ApplyForce(body.id, Vec2{3.0F, -1.0F}));
    REQUIRE(world.ApplyTorque(body.id, 6.0F));
    REQUIRE(world.Step(kFrameDt));
    state = world.GetBody(body.id);
    REQUIRE(state != nullptr);
    const Real expectedVx = 5.0F / mass * kFrameDt;
    const Real expectedVy = -1.0F / mass * kFrameDt;
    const Real expectedAngular = 6.0F * inverseMoment * kFrameDt;
    REQUIRE(Near(state->linearVelocity.x, expectedVx, kVelocityTolerance));
    REQUIRE(Near(state->linearVelocity.y, expectedVy, kVelocityTolerance));
    REQUIRE(Near(state->angularVelocity, expectedAngular, kVelocityTolerance));
    REQUIRE(Near(state->force.x, 0.0F, kSmallTolerance));
    REQUIRE(Near(state->force.y, 0.0F, kSmallTolerance));
    REQUIRE(Near(state->torque, 0.0F, kSmallTolerance));

    // A second step without forces keeps the same velocity (zero gravity/damping).
    REQUIRE(world.Step(kFrameDt));
    state = world.GetBody(body.id);
    REQUIRE(state != nullptr);
    REQUIRE(Near(state->linearVelocity.x, expectedVx, kVelocityTolerance));
    REQUIRE(Near(state->linearVelocity.y, expectedVy, kVelocityTolerance));
    REQUIRE(Near(state->angularVelocity, expectedAngular, kVelocityTolerance));
}

TEST_CASE("sleep thresholds and timers isolate fast bodies and sync connected islands",
          "[dynamics][sleep]") {
    {
        World world;
        REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
        const auto slow = world.AddBody(DynamicCircle(Vec2{0.0F, 0.0F}, 0.5F));
        BodyDef fastDef = DynamicCircle(Vec2{5.0F, 0.0F}, 0.5F);
        fastDef.linearVelocity = Vec2{kLinearSleepTolerance * 2.5F, 0.0F};
        const auto fast = world.AddBody(fastDef);
        REQUIRE(slow.Ok());
        REQUIRE(fast.Ok());

        const int steps = static_cast<int>(2.0F / kFrameDt);
        for (int step = 0; step < steps; ++step) {
            REQUIRE(world.Step(kFrameDt));
        }
        const WorldStats stats = world.Stats();
        REQUIRE(stats.sleepingBodies == 1U);
        REQUIRE(stats.awakeBodies == 1U);
        const Body* slowBody = world.GetBody(slow.id);
        const Body* fastBody = world.GetBody(fast.id);
        REQUIRE(slowBody != nullptr);
        REQUIRE(fastBody != nullptr);
        REQUIRE_FALSE(slowBody->awake);
        REQUIRE(fastBody->awake);
        const Real fastSpeed = kLinearSleepTolerance * 2.5F;
        REQUIRE(Near(fastBody->linearVelocity.x, fastSpeed, kVelocityTolerance));
        const Real expectedX = 5.0F + fastSpeed * static_cast<Real>(steps) * kFrameDt;
        REQUIRE(Near(fastBody->transform.Translation().x, expectedX, kPositionTolerance));
    }

    {
        World world;
        REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
        const auto first = world.AddBody(DynamicCircle(Vec2{0.0F, 0.0F}, 0.5F));
        const auto second = world.AddBody(DynamicCircle(Vec2{0.0F, 2.0F}, 0.5F));
        REQUIRE(first.Ok());
        REQUIRE(second.Ok());

        DistanceJointDef jointDef{};
        jointDef.bodyA = first.id;
        jointDef.bodyB = second.id;
        jointDef.length = 2.0F;
        REQUIRE(world.AddDistanceJoint(jointDef).Ok());

        // A connected member moving above the sleep tolerance keeps the whole
        // island awake; both bodies move together so the rod length is constant.
        const Real fastSpeed = kLinearSleepTolerance * 2.5F;
        REQUIRE(world.SetLinearVelocity(first.id, Vec2{fastSpeed, 0.0F}));
        REQUIRE(world.SetLinearVelocity(second.id, Vec2{fastSpeed, 0.0F}));
        const int longRun = static_cast<int>(2.0F / kFrameDt);
        for (int step = 0; step < longRun; ++step) {
            REQUIRE(world.Step(kFrameDt));
        }
        REQUIRE(world.Stats().sleepingBodies == 0U);
        REQUIRE(world.Stats().awakeBodies == 2U);

        // Slowing both resets the island timer; after kTimeToSleep both sleep together.
        REQUIRE(world.SetLinearVelocity(first.id, Vec2{0.0F, 0.0F}));
        REQUIRE(world.SetLinearVelocity(second.id, Vec2{0.0F, 0.0F}));
        REQUIRE(world.SetAngularVelocity(first.id, kAngularSleepTolerance * 0.5F));
        const int settleSteps = static_cast<int>(kTimeToSleep / kFrameDt) + kSleepMarginSteps;
        for (int step = 0; step < settleSteps; ++step) {
            REQUIRE(world.Step(kFrameDt));
        }
        const WorldStats stats = world.Stats();
        REQUIRE(stats.sleepingBodies == 2U);
        REQUIRE(stats.awakeBodies == 0U);
        const Body* firstBody = world.GetBody(first.id);
        const Body* secondBody = world.GetBody(second.id);
        REQUIRE(firstBody != nullptr);
        REQUIRE(secondBody != nullptr);
        REQUIRE_FALSE(firstBody->awake);
        REQUIRE_FALSE(secondBody->awake);
        REQUIRE(Near(firstBody->angularVelocity, 0.0F, kSmallTolerance));
        REQUIRE(Near(secondBody->angularVelocity, 0.0F, kSmallTolerance));
    }
}

TEST_CASE("islands sleep and wake together through impulses, forces and setters",
          "[dynamics][sleep]") {
    World world;
    BodyId ground{};
    BodyId bottom{};
    BodyId top{};
    REQUIRE(BuildSleepingStack(world, ground, bottom, top));
    REQUIRE(SettleUntilSleeping(world, 2U));

    REQUIRE(world.ApplyLinearImpulse(top, Vec2{0.5F, 1.0F}));
    const Body* topBody = world.GetBody(top);
    REQUIRE(topBody != nullptr);
    REQUIRE(topBody->awake);
    REQUIRE(world.Step(kFrameDt));
    const Body* bottomBody = world.GetBody(bottom);
    topBody = world.GetBody(top);
    REQUIRE(bottomBody != nullptr);
    REQUIRE(topBody != nullptr);
    REQUIRE(bottomBody->awake);
    REQUIRE(topBody->awake);
    REQUIRE(world.Stats().awakeBodies == 2U);
    REQUIRE(world.Stats().sleepingBodies == 0U);

    REQUIRE(SettleUntilSleeping(world, 2U));
    REQUIRE(world.ApplyForce(top, Vec2{1.0F, 0.0F}));
    topBody = world.GetBody(top);
    REQUIRE(topBody != nullptr);
    REQUIRE(topBody->awake);
    REQUIRE(world.Step(kFrameDt));
    bottomBody = world.GetBody(bottom);
    REQUIRE(bottomBody != nullptr);
    REQUIRE(bottomBody->awake);

    // Forced sleep zeroes velocities and clears pending forces.
    REQUIRE(world.SetBodyAwake(top, true));
    REQUIRE(world.SetLinearVelocity(top, Vec2{4.0F, 3.0F}));
    REQUIRE(world.SetAngularVelocity(top, 2.0F));
    REQUIRE(world.ApplyForce(top, Vec2{10.0F, 0.0F}));
    REQUIRE(world.ApplyTorque(top, 5.0F));
    REQUIRE(world.SetBodyAwake(top, false));
    topBody = world.GetBody(top);
    REQUIRE(topBody != nullptr);
    REQUIRE_FALSE(topBody->awake);
    REQUIRE(Near(topBody->linearVelocity.Length(), 0.0F, kSmallTolerance));
    REQUIRE(Near(topBody->angularVelocity, 0.0F, kSmallTolerance));
    REQUIRE(Near(topBody->force.Length(), 0.0F, kSmallTolerance));
    REQUIRE(Near(topBody->torque, 0.0F, kSmallTolerance));

    REQUIRE_FALSE(world.SetBodyAwake(ground, false));
    REQUIRE_FALSE(world.SetBodyAwake(BodyId{}, true));
    REQUIRE_FALSE(world.SetBodyAwake(BodyId{}, false));
    REQUIRE(world.ApplyLinearImpulse(top, Vec2{0.0F, 0.5F}));
    topBody = world.GetBody(top);
    REQUIRE(topBody != nullptr);
    REQUIRE(topBody->awake);
    REQUIRE(world.Step(kFrameDt));
    bottomBody = world.GetBody(bottom);
    REQUIRE(bottomBody != nullptr);
    REQUIRE(bottomBody->awake);

    // Kinematic contact wakes a sleeping island when it enters contact.
    REQUIRE(SettleUntilSleeping(world, 2U));
    BodyDef kinematicDef = KinematicBox(Vec2{0.0F, 3.0F}, 0.25F, 0.25F);
    kinematicDef.linearVelocity = Vec2{0.0F, -1.5F};
    const auto kinematic = world.AddBody(kinematicDef);
    REQUIRE(kinematic.Ok());
    bool wokeByContact = false;
    for (int step = 0; step < 120 && !wokeByContact; ++step) {
        REQUIRE(world.Step(kFrameDt));
        const Body* bottomNow = world.GetBody(bottom);
        const Body* topNow = world.GetBody(top);
        REQUIRE(bottomNow != nullptr);
        REQUIRE(topNow != nullptr);
        wokeByContact = bottomNow->awake && topNow->awake;
    }
    REQUIRE(wokeByContact);
}

TEST_CASE("collision filters gate contacts and events and can be changed at runtime",
          "[dynamics][events][filter]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    const auto fixed = world.AddBody(StaticBox(Vec2{0.0F, 0.0F}, 1.0F, 1.0F));
    const auto mover = world.AddBody(KinematicBox(Vec2{0.0F, 0.0F}, 0.5F, 0.5F));
    REQUIRE(fixed.Ok());
    REQUIRE(mover.Ok());

    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().size() == 1U);
    REQUIRE(HasEvent(world, ContactEventType::Begin, fixed.id, mover.id, false));

    CollisionFilter blockFixed{};
    blockFixed.categoryBits = 0x00000001U;
    blockFixed.maskBits = 0x00000002U;
    REQUIRE(world.SetFilter(fixed.id, blockFixed));
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().empty());
    REQUIRE(HasEvent(world, ContactEventType::End, fixed.id, mover.id, false));
    REQUIRE(world.Stats().narrowphasePairs == 0U);

    CollisionFilter blockedMover{};
    blockedMover.categoryBits = 0x00000001U;
    blockedMover.maskBits = 0x00000001U;
    REQUIRE(world.SetFilter(mover.id, blockedMover));
    REQUIRE_FALSE(world.SetFilter(BodyId{}, blockFixed));
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().empty());

    // A shared positive group overrides the category/mask mismatch.
    CollisionFilter positiveGroup{};
    positiveGroup.categoryBits = 0x00000004U;
    positiveGroup.maskBits = 0x00000000U;
    positiveGroup.groupIndex = 7;
    REQUIRE(world.SetFilter(fixed.id, positiveGroup));
    REQUIRE(world.SetFilter(mover.id, positiveGroup));
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().size() == 1U);
    REQUIRE(HasEvent(world, ContactEventType::Begin, fixed.id, mover.id, false));

    // A shared negative group blocks collisions regardless of category/mask.
    CollisionFilter negativeGroup{};
    negativeGroup.categoryBits = 0xFFFFFFFFU;
    negativeGroup.maskBits = 0xFFFFFFFFU;
    negativeGroup.groupIndex = -7;
    REQUIRE(world.SetFilter(fixed.id, negativeGroup));
    REQUIRE(world.SetFilter(mover.id, negativeGroup));
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.Contacts().empty());
    REQUIRE(HasEvent(world, ContactEventType::End, fixed.id, mover.id, false));

    // Removing the mover cleans up previous touching state.
    REQUIRE(world.RemoveBody(mover.id));
    REQUIRE(world.Step(kFrameDt));
    REQUIRE(world.ContactEvents().empty());
}
