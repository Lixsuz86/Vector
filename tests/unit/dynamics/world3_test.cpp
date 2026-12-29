#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <vectors/collision/shapes3d.hpp>
#include <vectors/constraints/joints3d.hpp>
#include <vectors/dynamics/body3.hpp>
#include <vectors/dynamics/material.hpp>
#include <vectors/math/mat3.hpp>
#include <vectors/math/quat.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/transform3.hpp>
#include <vectors/math/vec3.hpp>
#include <vectors/world/debug_draw3d.hpp>
#include <vectors/world/world3.hpp>

#include "near.hpp"

namespace {

using vectors::AABB3;
using vectors::BallSocketJoint3Def;
using vectors::Body3;
using vectors::Body3Def;
using vectors::Body3Error;
using vectors::Body3Result;
using vectors::BodyId;
using vectors::BodyType;
using vectors::ContactEvent3;
using vectors::ContactEventType;
using vectors::ContactView3;
using vectors::DebugColor;
using vectors::DebugDraw3;
using vectors::DebugDrawOptions3;
using vectors::DistanceJoint3Def;
using vectors::FixedJoint3Def;
using vectors::HingeJoint3Def;
using vectors::Joint3Error;
using vectors::Joint3Result;
using vectors::Joint3Type;
using vectors::Joint3View;
using vectors::JointId;
using vectors::MakeBox3;
using vectors::MakeCapsule;
using vectors::MakeConvexHull;
using vectors::MakeSphere;
using vectors::Material;
using vectors::Quat;
using vectors::RayCastHit3;
using vectors::Real;
using vectors::Shape3;
using vectors::SliderJoint3Def;
using vectors::Transform3;
using vectors::Vec3;
using vectors::World3;
using vectors::WorldStats;
using vectors::tests::Near;

constexpr Real kDt = 1.0F / 60.0F;
constexpr Real kAnalysisDt = 1.0F / 240.0F;
constexpr Real kPositionTol = 1.0e-3F;
constexpr Real kVelocityTol = 1.0e-3F;
constexpr Real kNormalTol = 1.0e-3F;

Shape3 SphereShape(Real radius) {
    const auto result = MakeSphere(radius);
    REQUIRE(result.Ok());
    return result.shape;
}

Shape3 BoxShape(const Vec3& halfExtents) {
    const auto result = MakeBox3(halfExtents);
    REQUIRE(result.Ok());
    return result.shape;
}

Shape3 CapsuleShape(Real radius, Real halfHeight) {
    const auto result = MakeCapsule(radius, halfHeight);
    REQUIRE(result.Ok());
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

bool IsFiniteVec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool IsFiniteBody(const Body3& body) {
    const Quat& rotation = body.transform.Rotation();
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

} // namespace

TEST_CASE("World3 validates body definitions and rejects invalid input without mutation",
          "[dynamics][world3]") {
    World3 world;
    REQUIRE(world.Gravity().y == -9.81F);
    REQUIRE(!world.SetGravity(Vec3{0.0F, std::numeric_limits<Real>::quiet_NaN(), 0.0F}));

    REQUIRE(!world.Step(0.0F));
    REQUIRE(!world.Step(-1.0F));
    REQUIRE(!world.Step(std::numeric_limits<Real>::infinity()));

    Body3Def valid = DynamicDef(SphereShape(0.5F), Vec3{0.0F, 2.0F, 0.0F});

    Body3Def invalidShape = valid;
    invalidShape.shape = Shape3{};
    REQUIRE(world.AddBody(invalidShape).error == Body3Error::InvalidShape);

    Body3Def invalidMaterial = valid;
    invalidMaterial.material.friction = -0.1F;
    REQUIRE(world.AddBody(invalidMaterial).error == Body3Error::InvalidMaterial);
    invalidMaterial.material = Material{};
    invalidMaterial.material.restitution = 1.5F;
    REQUIRE(world.AddBody(invalidMaterial).error == Body3Error::InvalidMaterial);

    Body3Def invalidDensity = valid;
    invalidDensity.density = 0.0F;
    REQUIRE(world.AddBody(invalidDensity).error == Body3Error::InvalidDensity);

    Body3Def invalidDamping = valid;
    invalidDamping.linearDamping = -0.01F;
    REQUIRE(world.AddBody(invalidDamping).error == Body3Error::InvalidDamping);

    Body3Def invalidTransform = valid;
    invalidTransform.transform =
        Transform3{Quat{}, Vec3{std::numeric_limits<Real>::quiet_NaN(), 0.0F, 0.0F}};
    REQUIRE(world.AddBody(invalidTransform).error == Body3Error::InvalidTransform);

    Body3Def invalidVelocity = valid;
    invalidVelocity.linearVelocity = Vec3{0.0F, std::numeric_limits<Real>::infinity(), 0.0F};
    REQUIRE(world.AddBody(invalidVelocity).error == Body3Error::InvalidVelocity);

    REQUIRE(world.BodyCount() == 0U);
    REQUIRE(world.Stats().bodyCount == 0U);

    const Body3Result added = world.AddBody(valid);
    REQUIRE(added.Ok());
    REQUIRE(world.BodyCount() == 1U);
    REQUIRE(world.ContainsBody(added.id));
    const Body3* body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    REQUIRE(body->active);
    REQUIRE(Near(body->mass, 4.0F / 3.0F * vectors::kPi * 0.125F, 1.0e-4F));

    REQUIRE(world.SetLinearVelocity(added.id, Vec3{1.0F, 2.0F, 3.0F}));
    REQUIRE(!world.SetLinearVelocity(added.id,
                                     Vec3{std::numeric_limits<Real>::quiet_NaN(), 0.0F, 0.0F}));
    REQUIRE(world.RemoveBody(added.id));
    REQUIRE(!world.ContainsBody(added.id));
    REQUIRE(!world.RemoveBody(added.id));
    REQUIRE(world.GetBody(added.id) == nullptr);
    REQUIRE(world.BodyCount() == 0U);
}

TEST_CASE("World3 free fall and projectile match analytical solutions", "[dynamics][world3]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const Shape3 sphere = SphereShape(0.25F);

    Body3Def faller = DynamicDef(sphere, Vec3{0.0F, 10.0F, 0.0F});
    faller.linearDamping = 0.0F;
    const Body3Result freeFall = world.AddBody(faller);
    REQUIRE(freeFall.Ok());

    Body3Def projectile = DynamicDef(sphere, Vec3{-5.0F, 10.0F, 2.0F});
    projectile.linearVelocity = Vec3{3.0F, 5.0F, -1.0F};
    const Body3Result thrown = world.AddBody(projectile);
    REQUIRE(thrown.Ok());

    const Real totalTime = 0.75F;
    const int steps = static_cast<int>(totalTime / kAnalysisDt + 0.5F);
    Real elapsed = 0.0F;
    for (int step = 0; step < steps; ++step) {
        REQUIRE(world.Step(kAnalysisDt));
        elapsed += kAnalysisDt;
    }

    const Body3* freeBody = world.GetBody(freeFall.id);
    const Body3* throwBody = world.GetBody(thrown.id);
    REQUIRE(freeBody != nullptr);
    REQUIRE(throwBody != nullptr);
    // Semi-implicit Euler: y_n = y0 + g * dt^2 * n(n+1)/2, v_n = g * n * dt.
    const Real expectedFallY =
        10.0F - 9.81F * kAnalysisDt * kAnalysisDt * 0.5F * static_cast<Real>(steps * (steps + 1));
    REQUIRE(Near(freeBody->linearVelocity.y, -9.81F * elapsed, 1.0e-2F));
    REQUIRE(Near(freeBody->transform.Translation().y, expectedFallY, 2.0e-2F));
    REQUIRE(Near(freeBody->linearVelocity.x, 0.0F, kVelocityTol));
    REQUIRE(Near(freeBody->linearVelocity.z, 0.0F, kVelocityTol));

    REQUIRE(Near(throwBody->linearVelocity.x, 3.0F, kVelocityTol));
    REQUIRE(Near(throwBody->linearVelocity.z, -1.0F, kVelocityTol));
    const Real expectedThrowY =
        10.0F + 5.0F * elapsed -
        9.81F * kAnalysisDt * kAnalysisDt * 0.5F * static_cast<Real>(steps * (steps + 1));
    REQUIRE(Near(throwBody->transform.Translation().x, -5.0F + 3.0F * elapsed, 2.0e-2F));
    REQUIRE(Near(throwBody->transform.Translation().z, 2.0F - elapsed, 2.0e-2F));
    REQUIRE(Near(throwBody->transform.Translation().y, expectedThrowY, 2.0e-2F));
    REQUIRE(AllBodiesFinite(world));
}

TEST_CASE("World3 oblique dynamic collision conserves momentum and applies restitution",
          "[dynamics][world3]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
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
    REQUIRE(a.Ok());
    REQUIRE(b.Ok());
    const Real massA = world.GetBody(a.id)->mass;
    const Real massB = world.GetBody(b.id)->mass;
    const Vec3 initialMomentum = defA.linearVelocity * massA + defB.linearVelocity * massB;

    // Drive the spheres into an oblique contact along a line tilted off the X axis.
    const Vec3 delta =
        world.GetBody(b.id)->transform.Translation() - world.GetBody(a.id)->transform.Translation();
    const Vec3 normal = delta.NormalizedOrZero();
    const Vec3 velocityA = world.GetBody(a.id)->linearVelocity;
    const Vec3 velocityB = world.GetBody(b.id)->linearVelocity;
    const Real initialRelativeNormal = vectors::Dot(velocityB - velocityA, normal);
    REQUIRE(initialRelativeNormal < 0.0F);

    bool touched = false;
    Vec3 contactNormal = normal;
    for (int step = 0; step < 240; ++step) {
        REQUIRE(world.Step(kAnalysisDt));
        if (world.Stats().contactConstraints > 0U) {
            if (!touched) {
                for (const ContactView3& contact : world.Contacts()) {
                    if (contact.bodyA == a.id && contact.bodyB == b.id) {
                        contactNormal = contact.manifold.normal;
                    } else if (contact.bodyA == b.id && contact.bodyB == a.id) {
                        contactNormal = -contact.manifold.normal;
                    }
                }
            }
            touched = true;
        }
    }
    REQUIRE(touched);
    const Body3* bodyA = world.GetBody(a.id);
    const Body3* bodyB = world.GetBody(b.id);
    REQUIRE(bodyA != nullptr);
    REQUIRE(bodyB != nullptr);
    const Vec3 finalMomentum =
        bodyA->linearVelocity * bodyA->mass + bodyB->linearVelocity * bodyB->mass;
    const Vec3 momentumError = finalMomentum - initialMomentum;
    REQUIRE(momentumError.Length() <= 2.0e-2F);

    // Frictionless contact preserves tangential relative velocity.
    const Vec3 relativeVelocity = velocityB - velocityA;
    const Vec3 tangentRelative =
        relativeVelocity - contactNormal * vectors::Dot(relativeVelocity, contactNormal);
    const Vec3 finalRelative = bodyB->linearVelocity - bodyA->linearVelocity;
    const Vec3 finalTangent =
        finalRelative - contactNormal * vectors::Dot(finalRelative, contactNormal);
    REQUIRE((finalTangent - tangentRelative).Length() <= 3.0e-2F);
    // Separation speed should be close to -e times the approach speed.
    const Real relativeNormal = vectors::Dot(relativeVelocity, contactNormal);
    REQUIRE(relativeNormal < 0.0F);
    const Real finalNormal = vectors::Dot(finalRelative, contactNormal);
    REQUIRE(finalNormal >= -0.8F * relativeNormal - 2.0e-2F);
    REQUIRE(finalNormal > 0.0F);
}

TEST_CASE("World3 dynamic box stack settles and sleeps without sinking", "[dynamics][world3]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    Body3Def floorDef = StaticDef(BoxShape(Vec3{6.0F, 0.5F, 6.0F}), Vec3{0.0F, -0.5F, 0.0F});
    floorDef.material = floorMaterial;
    REQUIRE(world.AddBody(floorDef).Ok());

    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.0F;
    const Shape3 box = BoxShape(Vec3{0.45F, 0.45F, 0.45F});
    std::vector<BodyId> boxes;
    for (int i = 0; i < 10; ++i) {
        Body3Def def = DynamicDef(box, Vec3{0.0F, 0.46F + static_cast<Real>(i) * 0.92F, 0.0F});
        def.material = boxMaterial;
        const Body3Result result = world.AddBody(def);
        REQUIRE(result.Ok());
        boxes.push_back(result.id);
    }

    Real maxPenetration = 0.0F;
    for (int step = 0; step < 15 * 60; ++step) {
        REQUIRE(world.Step(kDt));
        for (const ContactView3& contact : world.Contacts()) {
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
            }
        }
    }
    REQUIRE(AllBodiesFinite(world));
    REQUIRE(maxPenetration <= 0.08F);
    for (std::size_t i = 0U; i < boxes.size(); ++i) {
        const Body3* body = world.GetBody(boxes[i]);
        REQUIRE(body != nullptr);
        REQUIRE(std::fabs(body->transform.Translation().x) <= 0.35F);
        REQUIRE(std::fabs(body->transform.Translation().z) <= 0.35F);
        REQUIRE(body->transform.Translation().y >= 0.40F);
    }
    const WorldStats stats = world.Stats();
    REQUIRE(stats.sleepingBodies == 10U);
    REQUIRE(stats.awakeBodies == 0U);
    REQUIRE(stats.solvedContactConstraints == 0U);
    REQUIRE(world.Step(kDt));
    REQUIRE(world.Stats().solvedContactConstraints == 0U);
    REQUIRE(world.Stats().awakeBodies == 0U);
}

TEST_CASE("World3 ray casts hit sphere, box, capsule and convex hull analytically",
          "[dynamics][world3][queries]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
    const auto sphere = world.AddBody(StaticDef(SphereShape(1.0F), Vec3{0.0F, 0.0F, 0.0F}));
    const auto box =
        world.AddBody(StaticDef(BoxShape(Vec3{1.0F, 2.0F, 1.5F}), Vec3{5.0F, 0.0F, 0.0F}));
    const auto capsule =
        world.AddBody(StaticDef(CapsuleShape(0.5F, 2.0F), Vec3{10.0F, 0.0F, 0.0F}));
    const std::vector<Vec3> hullPoints{Vec3{1.0F, 0.0F, 0.0F}, Vec3{-1.0F, 0.0F, 0.0F},
                                       Vec3{0.0F, 1.0F, 0.0F}, Vec3{0.0F, -1.0F, 0.0F},
                                       Vec3{0.0F, 0.0F, 1.0F}, Vec3{0.0F, 0.0F, -1.0F}};
    const auto hullShape = MakeConvexHull(hullPoints);
    REQUIRE(hullShape.Ok());
    const auto hull = world.AddBody(StaticDef(hullShape.shape, Vec3{15.0F, 0.0F, 0.0F}));
    REQUIRE(sphere.Ok());
    REQUIRE(box.Ok());
    REQUIRE(capsule.Ok());
    REQUIRE(hull.Ok());

    RayCastHit3 hit{};
    REQUIRE(world.RayCast(Vec3{-5.0F, 0.0F, 0.0F}, Vec3{1.0F, 0.0F, 0.0F}, 20.0F, hit));
    REQUIRE(hit.body == sphere.id);
    REQUIRE(Near(hit.distance, 4.0F, kPositionTol));
    REQUIRE(Near(hit.point.x, -1.0F, kPositionTol));
    REQUIRE(Near(hit.normal.x, -1.0F, kPositionTol));

    // Non-normalized direction and box minimum-distance tie favour lower slot.
    REQUIRE(world.RayCast(Vec3{0.0F, 0.0F, 0.0F}, Vec3{3.0F, 0.0F, 0.0F}, 20.0F, hit));
    REQUIRE(hit.body == sphere.id);
    REQUIRE(Near(hit.distance, 0.0F, kPositionTol));
    REQUIRE(Near(hit.normal.x, -1.0F, kPositionTol));

    REQUIRE(world.RayCast(Vec3{5.0F, 0.0F, -5.0F}, Vec3{0.0F, 0.0F, 2.0F}, 20.0F, hit));
    REQUIRE(hit.body == box.id);
    REQUIRE(Near(hit.distance, 3.5F, kPositionTol));
    REQUIRE(Near(hit.point.z, -1.5F, kPositionTol));
    REQUIRE(Near(hit.normal.z, -1.0F, kPositionTol));

    REQUIRE(world.RayCast(Vec3{10.0F, 0.0F, 5.0F}, Vec3{0.0F, 0.0F, -1.0F}, 20.0F, hit));
    REQUIRE(hit.body == capsule.id);
    REQUIRE(Near(hit.distance, 4.5F, kPositionTol));
    REQUIRE(Near(hit.point.z, 0.5F, kPositionTol));
    REQUIRE(Near(hit.normal.z, 1.0F, kPositionTol));

    REQUIRE(world.RayCast(Vec3{15.2F, 0.2F, 5.0F}, Vec3{0.0F, 0.0F, -1.0F}, 20.0F, hit));
    REQUIRE(hit.body == hull.id);
    REQUIRE(Near(hit.distance, 4.4F, kPositionTol));
    REQUIRE(Near(hit.point.z, 0.6F, kPositionTol));
    const Real kOctahedronFaceNormal = 0.577350269F;
    REQUIRE(Near(hit.normal.x, kOctahedronFaceNormal, kNormalTol));
    REQUIRE(Near(hit.normal.y, kOctahedronFaceNormal, kNormalTol));
    REQUIRE(Near(hit.normal.z, kOctahedronFaceNormal, kNormalTol));

    const RayCastHit3 sentinel{BodyId::FromParts(7U, 9U), Vec3{1.0F, 2.0F, 3.0F},
                               Vec3{4.0F, 5.0F, 6.0F}, 42.0F};
    RayCastHit3 unchanged = sentinel;
    REQUIRE(!world.RayCast(Vec3{-50.0F, 0.0F, 0.0F}, Vec3{1.0F, 0.0F, 0.0F}, 1.0F, unchanged));
    REQUIRE(unchanged.body == sentinel.body);
    REQUIRE(Near(unchanged.distance, sentinel.distance, kPositionTol));
    REQUIRE(!world.RayCast(Vec3{0.0F, 0.0F, 0.0F}, Vec3{0.0F, 0.0F, 0.0F}, 10.0F, unchanged));
    REQUIRE(!world.RayCast(Vec3{0.0F, 0.0F, 0.0F}, Vec3{1.0F, 0.0F, 0.0F}, -1.0F, unchanged));

    std::vector<BodyId> inRegion =
        world.QueryAabb(AABB3{Vec3{-2.0F, -2.0F, -2.0F}, Vec3{6.0F, 2.0F, 2.0F}});
    REQUIRE(inRegion.size() == 2U);
    REQUIRE(inRegion[0] == sphere.id);
    REQUIRE(inRegion[1] == box.id);
    REQUIRE(world.QueryAabb(AABB3{Vec3{3.0F, 0.0F, 0.0F}, Vec3{1.0F, 1.0F, 1.0F}}).empty());
}

TEST_CASE("World3 contact events, sensors and filters follow deterministic contracts",
          "[dynamics][world3]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
    const Shape3 sphere = SphereShape(0.5F);
    Body3Def a = DynamicDef(sphere, Vec3{-0.8F, 0.0F, 0.0F});
    a.linearVelocity = Vec3{1.0F, 0.0F, 0.0F};
    Body3Def b = DynamicDef(sphere, Vec3{0.8F, 0.0F, 0.0F});
    b.linearVelocity = Vec3{-1.0F, 0.0F, 0.0F};
    const auto bodyA = world.AddBody(a);
    const auto bodyB = world.AddBody(b);
    REQUIRE(bodyA.Ok());
    REQUIRE(bodyB.Ok());

    bool sawBegin = false;
    for (int step = 0; step < 30; ++step) {
        REQUIRE(world.Step(kDt));
        for (const ContactEvent3& event : world.ContactEvents()) {
            REQUIRE(event.bodyA == bodyA.id);
            REQUIRE(event.bodyB == bodyB.id);
            REQUIRE(!event.isSensor);
            if (event.type == ContactEventType::Begin) {
                sawBegin = true;
            }
        }
    }
    REQUIRE(sawBegin);

    World3 sensorWorld;
    REQUIRE(sensorWorld.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
    Body3Def sensor = StaticDef(BoxShape(Vec3{1.0F, 1.0F, 1.0F}), Vec3{0.0F, 0.0F, 0.0F});
    sensor.isSensor = true;
    const auto sensorResult = sensorWorld.AddBody(sensor);
    Body3Def mover = DynamicDef(sphere, Vec3{-2.0F, 0.0F, 0.0F});
    mover.linearVelocity = Vec3{4.0F, 0.0F, 0.0F};
    const auto moverResult = sensorWorld.AddBody(mover);
    REQUIRE(sensorResult.Ok());
    REQUIRE(moverResult.Ok());
    Real maxX = -10.0F;
    bool sensorBegin = false;
    for (int step = 0; step < 120; ++step) {
        REQUIRE(sensorWorld.Step(kDt));
        maxX = std::max(maxX, sensorWorld.GetBody(moverResult.id)->transform.Translation().x);
        REQUIRE(sensorWorld.Stats().contactConstraints == 0U);
        for (const ContactEvent3& event : sensorWorld.ContactEvents()) {
            if (event.type == ContactEventType::Begin && event.isSensor) {
                sensorBegin = true;
            }
        }
    }
    REQUIRE(sensorBegin);
    REQUIRE(maxX > 3.0F);
}

TEST_CASE("World3 validates joint definitions and removes joints with bodies or explicitly",
          "[dynamics][world3][joints]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
    const Shape3 sphere = SphereShape(0.25F);
    const auto staticBody = world.AddBody(StaticDef(sphere, Vec3{0.0F, 0.0F, 0.0F}));
    const auto dynamicBody = world.AddBody(DynamicDef(sphere, Vec3{0.5F, 0.0F, 0.0F}));
    REQUIRE(staticBody.Ok());
    REQUIRE(dynamicBody.Ok());

    BallSocketJoint3Def ball{};
    ball.bodyA = BodyId{};
    ball.bodyB = dynamicBody.id;
    REQUIRE(world.AddBallSocketJoint(ball).error == Joint3Error::InvalidBody);
    ball.bodyA = dynamicBody.id;
    ball.bodyB = dynamicBody.id;
    REQUIRE(world.AddBallSocketJoint(ball).error == Joint3Error::SameBody);

    HingeJoint3Def hinge{};
    hinge.bodyA = staticBody.id;
    hinge.bodyB = dynamicBody.id;
    hinge.localAxisA = Vec3{0.0F, 0.0F, 0.0F};
    REQUIRE(world.AddHingeJoint(hinge).error == Joint3Error::InvalidParameter);
    hinge.localAxisA = Vec3{0.0F, 1.0F, 0.0F};
    hinge.enableLimit = true;
    hinge.lowerAngle = 1.0F;
    hinge.upperAngle = 0.5F;
    REQUIRE(world.AddHingeJoint(hinge).error == Joint3Error::InvalidParameter);
    hinge.lowerAngle = -0.5F;
    hinge.upperAngle = 0.5F;
    hinge.enableMotor = true;
    hinge.maxMotorTorque = -1.0F;
    REQUIRE(world.AddHingeJoint(hinge).error == Joint3Error::InvalidParameter);

    SliderJoint3Def slider{};
    slider.bodyA = staticBody.id;
    slider.bodyB = dynamicBody.id;
    slider.localAxisA = Vec3{0.0F, 0.0F, 0.0F};
    REQUIRE(world.AddSliderJoint(slider).error == Joint3Error::InvalidParameter);

    DistanceJoint3Def distance{};
    distance.bodyA = staticBody.id;
    distance.bodyB = dynamicBody.id;
    distance.length = 0.0F;
    REQUIRE(world.AddDistanceJoint(distance).error == Joint3Error::InvalidParameter);
    distance.length = 0.5F;
    distance.localAnchorA = Vec3{std::numeric_limits<Real>::quiet_NaN(), 0.0F, 0.0F};
    REQUIRE(world.AddDistanceJoint(distance).error == Joint3Error::InvalidParameter);

    FixedJoint3Def fixed{};
    fixed.bodyA = staticBody.id;
    fixed.bodyB = dynamicBody.id;
    REQUIRE(world.AddFixedJoint(fixed).Ok());
    REQUIRE(world.JointCount() == 1U);
    const JointId fixedId =
        world.GetJoint(world.Joints()[0].id) != nullptr ? world.Joints()[0].id : JointId{};
    REQUIRE(world.GetJoint(fixedId) != nullptr);
    REQUIRE(world.GetJoint(fixedId)->type == Joint3Type::Fixed);
    REQUIRE(world.Joints().size() == 1U);

    ball.bodyA = staticBody.id;
    ball.bodyB = dynamicBody.id;
    ball.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
    ball.localAnchorB = Vec3{-0.5F, 0.0F, 0.0F};
    const Joint3Result ballResult = world.AddBallSocketJoint(ball);
    REQUIRE(ballResult.Ok());
    REQUIRE(world.JointCount() == 2U);
    const Joint3View* ballView = world.GetJoint(ballResult.id);
    REQUIRE(ballView != nullptr);
    REQUIRE(ballView->type == Joint3Type::BallSocket);
    REQUIRE(Near(ballView->worldAnchorA.x, 0.0F, kPositionTol));
    REQUIRE(Near(ballView->worldAnchorB.x, 0.0F, kPositionTol));

    REQUIRE(world.RemoveJoint(fixedId));
    REQUIRE(!world.RemoveJoint(fixedId));
    REQUIRE(!world.ContainsJoint(fixedId));
    REQUIRE(world.JointCount() == 1U);
    REQUIRE(world.Joints().size() == 1U);

    REQUIRE(world.RemoveBody(dynamicBody.id));
    REQUIRE(world.JointCount() == 0U);
    REQUIRE(!world.ContainsJoint(ballResult.id));
    REQUIRE(world.Joints().empty());
}

TEST_CASE("World3 ball-socket pendulum preserves anchor length and near-conserves energy",
          "[dynamics][world3][joints]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const auto anchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{0.0F, 5.0F, 0.0F}));
    Body3Def bobDef = DynamicDef(SphereShape(0.2F), Vec3{1.0F, 5.0F, 0.0F});
    bobDef.linearDamping = 0.0F;
    bobDef.angularDamping = 0.0F;
    const auto bob = world.AddBody(bobDef);
    REQUIRE(anchor.Ok());
    REQUIRE(bob.Ok());

    BallSocketJoint3Def joint{};
    joint.bodyA = anchor.id;
    joint.bodyB = bob.id;
    joint.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
    joint.localAnchorB = Vec3{-1.0F, 0.0F, 0.0F};
    const Joint3Result jointResult = world.AddBallSocketJoint(joint);
    REQUIRE(jointResult.Ok());

    const Real gravity = 9.81F;
    const Body3* bobBody = world.GetBody(bob.id);
    const Real initialEnergy = 0.5F * bobBody->mass * bobBody->linearVelocity.LengthSquared() +
                               bobBody->mass * gravity * bobBody->transform.Translation().y;
    Real maximumLengthError = 0.0F;
    for (int step = 0; step < 240; ++step) {
        REQUIRE(world.Step(kDt));
        const Joint3View* view = world.GetJoint(jointResult.id);
        REQUIRE(view != nullptr);
        const Body3* current = world.GetBody(bob.id);
        REQUIRE(current != nullptr);
        maximumLengthError =
            std::max(maximumLengthError, (view->worldAnchorB - view->worldAnchorA).Length());
        const Real centerDistance =
            (current->transform.Translation() - Vec3{0.0F, 5.0F, 0.0F}).Length();
        REQUIRE(Near(centerDistance, 1.0F, 0.05F));
    }
    REQUIRE(maximumLengthError <= 0.03F);
    const Body3* finalBob = world.GetBody(bob.id);
    REQUIRE(finalBob != nullptr);
    const Real finalEnergy = 0.5F * finalBob->mass * finalBob->linearVelocity.LengthSquared() +
                             finalBob->mass * gravity * finalBob->transform.Translation().y;
    REQUIRE(std::fabs(finalEnergy - initialEnergy) <= 0.2F * initialEnergy);
    REQUIRE(AllBodiesFinite(world));
}

TEST_CASE("World3 hinge locks perpendicular rotation, reaches motor speed, and enforces limits",
          "[dynamics][world3][joints]") {
    const Shape3 cube = BoxShape(Vec3{0.5F, 0.5F, 0.5F});
    {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        REQUIRE(anchor.Ok());
        REQUIRE(body.Ok());
        HingeJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAxisA = Vec3{0.0F, 1.0F, 0.0F};
        def.enableMotor = true;
        def.motorSpeed = 2.0F;
        def.maxMotorTorque = 50.0F;
        REQUIRE(world.AddHingeJoint(def).Ok());
        REQUIRE(world.SetAngularVelocity(body.id, Vec3{4.0F, 0.0F, -3.0F}));
        for (int step = 0; step < 90; ++step) {
            REQUIRE(world.Step(kDt));
        }
        const Body3* current = world.GetBody(body.id);
        REQUIRE(current != nullptr);
        REQUIRE(Near(vectors::Dot(current->angularVelocity, Vec3{0.0F, 1.0F, 0.0F}), 2.0F, 0.05F));
        REQUIRE(Near(current->angularVelocity.x, 0.0F, 0.02F));
        REQUIRE(Near(current->angularVelocity.z, 0.0F, 0.02F));
    }
    {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        REQUIRE(anchor.Ok());
        REQUIRE(body.Ok());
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
        REQUIRE(hinge.Ok());
        for (int step = 0; step < 120; ++step) {
            REQUIRE(world.Step(kDt));
        }
        const Body3* current = world.GetBody(body.id);
        REQUIRE(current != nullptr);
        // Compare rotation about +Y against the body's initial identity orientation.
        const Quat relative = anchor.Ok() ? current->transform.Rotation() : Quat{};
        const Real angle = 2.0F * std::atan2(relative.y, relative.w);
        REQUIRE(angle >= 0.4F - 0.05F);
        REQUIRE(angle <= 0.4F + 0.08F);
        REQUIRE(std::fabs(current->angularVelocity.y) <= 0.05F);
    }
}

TEST_CASE("World3 slider locks perpendicular axes, reaches motor speed, and enforces limits",
          "[dynamics][world3][joints]") {
    const Shape3 cube = BoxShape(Vec3{0.4F, 0.4F, 0.4F});
    {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        REQUIRE(anchor.Ok());
        REQUIRE(body.Ok());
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
        REQUIRE(joint.Ok());
        REQUIRE(world.SetAngularVelocity(body.id, Vec3{2.0F, -5.0F, 3.0F}));
        REQUIRE(world.SetLinearVelocity(body.id, Vec3{0.0F, 4.0F, -2.0F}));
        for (int step = 0; step < 120; ++step) {
            REQUIRE(world.Step(kDt));
        }
        const Body3* current = world.GetBody(body.id);
        REQUIRE(current != nullptr);
        const Vec3 position = current->transform.Translation();
        REQUIRE(Near(position.x, 1.0F, 0.05F));
        REQUIRE(Near(position.y, 0.0F, 0.03F));
        REQUIRE(Near(position.z, 0.0F, 0.03F));
        REQUIRE(Near(current->linearVelocity.x, 0.0F, 0.05F));
        REQUIRE(Near(current->angularVelocity.Length(), 0.0F, 0.05F));
    }
    {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        const auto body = world.AddBody(DynamicDef(cube, Vec3{0.0F, 0.0F, 0.0F}));
        REQUIRE(anchor.Ok());
        REQUIRE(body.Ok());
        SliderJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAxisA = Vec3{1.0F, 0.0F, 0.0F};
        def.enableMotor = true;
        def.motorSpeed = 3.0F;
        def.maxMotorForce = 100.0F;
        REQUIRE(world.AddSliderJoint(def).Ok());
        for (int step = 0; step < 90; ++step) {
            REQUIRE(world.Step(kDt));
        }
        const Body3* current = world.GetBody(body.id);
        REQUIRE(current != nullptr);
        REQUIRE(Near(current->linearVelocity.x, 3.0F, 0.05F));
        REQUIRE(Near(current->linearVelocity.y, 0.0F, 0.03F));
        REQUIRE(Near(current->linearVelocity.z, 0.0F, 0.03F));
    }
}

TEST_CASE("World3 distance and fixed joints stay within length and orientation tolerances",
          "[dynamics][world3][joints]") {
    {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
        const auto anchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{0.0F, 5.0F, 0.0F}));
        Body3Def bobDef = DynamicDef(SphereShape(0.2F), Vec3{1.0F, 5.0F, 0.0F});
        bobDef.linearVelocity = Vec3{0.0F, 0.0F, 3.0F};
        const auto bob = world.AddBody(bobDef);
        REQUIRE(anchor.Ok());
        REQUIRE(bob.Ok());
        DistanceJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = bob.id;
        def.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
        def.localAnchorB = Vec3{0.0F, 0.0F, 0.0F};
        def.length = 1.0F;
        REQUIRE(world.AddDistanceJoint(def).Ok());
        Real maxError = 0.0F;
        for (int step = 0; step < 360; ++step) {
            REQUIRE(world.Step(kDt));
            const Body3* current = world.GetBody(bob.id);
            const Real distance =
                (current->transform.Translation() - Vec3{0.0F, 5.0F, 0.0F}).Length();
            maxError = std::max(maxError, std::fabs(distance - 1.0F));
        }
        REQUIRE(maxError <= 0.05F);
        REQUIRE(AllBodiesFinite(world));
    }
    {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
        const Shape3 cube = BoxShape(Vec3{0.25F, 0.25F, 0.25F});
        const auto anchor = world.AddBody(StaticDef(SphereShape(0.1F), Vec3{0.0F, 4.0F, 0.0F}));
        Body3Def bodyDef = DynamicDef(cube, Vec3{0.0F, 3.75F, 0.0F});
        bodyDef.linearVelocity = Vec3{0.5F, 0.0F, -0.5F};
        bodyDef.angularVelocity = Vec3{1.0F, 2.0F, -1.0F};
        const auto body = world.AddBody(bodyDef);
        REQUIRE(anchor.Ok());
        REQUIRE(body.Ok());
        FixedJoint3Def def{};
        def.bodyA = anchor.id;
        def.bodyB = body.id;
        def.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
        def.localAnchorB = Vec3{0.0F, 0.25F, 0.0F};
        const Joint3Result joint = world.AddFixedJoint(def);
        REQUIRE(joint.Ok());
        Real maxAnchorError = 0.0F;
        Real maxAngleError = 0.0F;
        for (int step = 0; step < 300; ++step) {
            REQUIRE(world.Step(kDt));
            const Joint3View* view = world.GetJoint(joint.id);
            const Body3* current = world.GetBody(body.id);
            REQUIRE(view != nullptr);
            REQUIRE(current != nullptr);
            maxAnchorError =
                std::max(maxAnchorError, (view->worldAnchorB - view->worldAnchorA).Length());
            const Quat rotation = current->transform.Rotation();
            const Real angle = 2.0F * std::acos(std::clamp(std::fabs(rotation.w), 0.0F, 1.0F));
            maxAngleError = std::max(maxAngleError, angle);
        }
        REQUIRE(maxAnchorError <= 0.03F);
        REQUIRE(maxAngleError <= 0.08F);
        REQUIRE(AllBodiesFinite(world));
    }
}

TEST_CASE("World3 jointed chain stays connected under gravity and perturbation",
          "[dynamics][world3][joints]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const Shape3 link = SphereShape(0.2F);
    const auto anchor = world.AddBody(StaticDef(link, Vec3{0.0F, 8.0F, 0.0F}));
    REQUIRE(anchor.Ok());
    struct Link {
        BodyId id{};
        JointId joint{};
    };
    std::vector<Link> links;
    BodyId previous = anchor.id;
    for (int i = 0; i < 7; ++i) {
        Body3Def def = DynamicDef(link, Vec3{0.0F, 7.6F - 0.5F * static_cast<Real>(i), 0.0F});
        if (i == 0) {
            def.linearVelocity = Vec3{1.5F, 0.0F, 0.5F};
        }
        const auto added = world.AddBody(def);
        REQUIRE(added.Ok());
        BallSocketJoint3Def joint{};
        joint.bodyA = previous;
        joint.bodyB = added.id;
        joint.localAnchorA = Vec3{0.0F, -0.2F, 0.0F};
        joint.localAnchorB = Vec3{0.0F, 0.2F, 0.0F};
        const Joint3Result jointResult = world.AddBallSocketJoint(joint);
        REQUIRE(jointResult.Ok());
        links.push_back(Link{added.id, jointResult.id});
        previous = added.id;
    }
    Real maxAnchorError = 0.0F;
    for (int step = 0; step < 300; ++step) {
        REQUIRE(world.Step(kDt));
        for (const Joint3View& view : world.Joints()) {
            maxAnchorError =
                std::max(maxAnchorError, (view.worldAnchorB - view.worldAnchorA).Length());
        }
    }
    REQUIRE(maxAnchorError <= 0.12F);
    REQUIRE(AllBodiesFinite(world));
    for (const Link& entry : links) {
        REQUIRE(world.ContainsBody(entry.id));
        REQUIRE(world.ContainsJoint(entry.joint));
    }
}

TEST_CASE("World3 collideConnected controls joint endpoint contact filtering",
          "[dynamics][world3][joints]") {
    const Shape3 sphere = SphereShape(0.5F);
    for (bool collideConnected : {false, true}) {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{0.0F, 0.0F, 0.0F}));
        const auto a = world.AddBody(StaticDef(sphere, Vec3{0.0F, 0.0F, 0.0F}));
        const auto b = world.AddBody(DynamicDef(sphere, Vec3{0.5F, 0.0F, 0.0F}));
        REQUIRE(a.Ok());
        REQUIRE(b.Ok());
        FixedJoint3Def joint{};
        joint.bodyA = a.id;
        joint.bodyB = b.id;
        joint.localAnchorA = Vec3{0.0F, 0.0F, 0.0F};
        joint.localAnchorB = Vec3{-0.5F, 0.0F, 0.0F};
        joint.collideConnected = collideConnected;
        const Joint3Result result = world.AddFixedJoint(joint);
        REQUIRE(result.Ok());
        REQUIRE(world.GetJoint(result.id)->collideConnected == collideConnected);
        REQUIRE(world.Step(kDt));
        if (collideConnected) {
            REQUIRE(world.Stats().contactConstraints > 0U);
        } else {
            REQUIRE(world.Stats().contactConstraints == 0U);
        }
    }
}

TEST_CASE("World3 debug draw emits deterministic geometry for bodies, joints and contacts",
          "[dynamics][world3][debug]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    const auto floor =
        world.AddBody(StaticDef(BoxShape(Vec3{4.0F, 0.5F, 4.0F}), Vec3{0.0F, -0.5F, 0.0F}));
    const auto box =
        world.AddBody(DynamicDef(BoxShape(Vec3{0.4F, 0.4F, 0.4F}), Vec3{0.0F, 0.42F, 0.0F}));
    REQUIRE(floor.Ok());
    REQUIRE(box.Ok());
    BallSocketJoint3Def joint{};
    joint.bodyA = floor.id;
    joint.bodyB = box.id;
    joint.localAnchorA = Vec3{0.0F, 0.5F, 0.0F};
    joint.localAnchorB = Vec3{0.0F, -0.42F, 0.0F};
    REQUIRE(world.AddBallSocketJoint(joint).Ok());
    REQUIRE(world.Step(kDt));

    struct Counts {
        int lines = 0;
        int points = 0;
    };
    DebugDrawOptions3 options{};
    options.shapes = true;
    options.aabbs = true;
    options.contacts = true;
    options.contactNormals = true;
    options.velocities = true;
    options.joints = true;
    options.centerOfMass = true;
    auto draw = DebugDraw3{};
    draw.userData = nullptr;
    draw.line = [](void* userData, const Vec3&, const Vec3&, DebugColor) {
        static_cast<Counts*>(userData)->lines++;
    };
    draw.point = [](void* userData, const Vec3&, Real, DebugColor) {
        static_cast<Counts*>(userData)->points++;
    };
    Counts first{};
    draw.userData = &first;
    world.DrawDebug(draw, options);
    Counts second{};
    draw.userData = &second;
    world.DrawDebug(draw, options);
    REQUIRE(first.lines > 0);
    REQUIRE(first.points > 0);
    REQUIRE(first.lines == second.lines);
    REQUIRE(first.points == second.points);

    DebugDraw3 empty{};
    world.DrawDebug(empty, options);
    World3 emptyWorld;
    emptyWorld.DrawDebug(draw, options);
}
