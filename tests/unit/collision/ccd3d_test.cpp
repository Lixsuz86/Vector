#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstdint>

#include <vectors/collision/collision_filter.hpp>
#include <vectors/collision/shapes3d.hpp>
#include <vectors/dynamics/body3.hpp>
#include <vectors/dynamics/body_type.hpp>
#include <vectors/dynamics/material.hpp>
#include <vectors/math/quat.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/transform3.hpp>
#include <vectors/math/vec3.hpp>
#include <vectors/world/world3.hpp>

#include "near.hpp"

namespace {

using vectors::Body3;
using vectors::Body3Def;
using vectors::BodyId;
using vectors::BodyType;
using vectors::CollisionFilter;
using vectors::ConvexHull;
using vectors::MakeBox3;
using vectors::MakeCapsule;
using vectors::MakeConvexHull;
using vectors::MakeSphere;
using vectors::Material;
using vectors::MotionQuality;
using vectors::Quat;
using vectors::Real;
using vectors::Shape3;
using vectors::Shape3Result;
using vectors::Transform3;
using vectors::Vec3;
using vectors::World3;
using vectors::tests::Near;

constexpr Real kCcd3dTestDt = 1.0F / 60.0F;
constexpr Real kCcd3dPositionTolerance = 8.0E-3F;
constexpr Real kCcd3dVelocityTolerance = 3.0E-2F;
constexpr Real kCcd3dOverlapTolerance = 8.0E-3F;
constexpr Real kCcd3dSpeed = 140.0F;

bool IsFiniteVec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool IsFiniteBody(const Body3& body) {
    const Quat rotation = body.transform.Rotation();
    return IsFiniteVec(body.transform.Translation()) && std::isfinite(rotation.w) &&
           std::isfinite(rotation.x) && std::isfinite(rotation.y) && std::isfinite(rotation.z) &&
           IsFiniteVec(body.linearVelocity) && IsFiniteVec(body.angularVelocity);
}

Material FrictionlessZeroRestitution() {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;
    return material;
}

Shape3 SphereShape(Real radius) {
    const Shape3Result result = MakeSphere(radius);
    REQUIRE(result.Ok());
    return result.shape;
}

Shape3 BoxShape(const Vec3& halfExtents) {
    const Shape3Result result = MakeBox3(halfExtents);
    REQUIRE(result.Ok());
    return result.shape;
}

Body3Def StaticBox(const Shape3& shape, const Vec3& position, const Material& material = {},
                   const Quat& rotation = Quat{}) {
    Body3Def def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform3{rotation, position};
    def.density = 1.0F;
    def.material = material;
    return def;
}

Body3Def DynamicSphere(Real radius, const Vec3& position, const Vec3& velocity,
                       MotionQuality quality, const Material& material = {}) {
    Body3Def def{};
    def.type = BodyType::Dynamic;
    def.shape = SphereShape(radius);
    def.transform = Transform3{Quat{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    def.motionQuality = quality;
    return def;
}

Body3Def DynamicBox(const Vec3& halfExtents, const Vec3& position, const Vec3& velocity,
                    MotionQuality quality, const Material& material = {}) {
    Body3Def def{};
    def.type = BodyType::Dynamic;
    def.shape = BoxShape(halfExtents);
    def.transform = Transform3{Quat{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    def.motionQuality = quality;
    return def;
}

Body3Def KinematicBox(const Shape3& shape, const Vec3& position, const Vec3& velocity,
                      const Material& material = {}) {
    Body3Def def{};
    def.type = BodyType::Kinematic;
    def.shape = shape;
    def.transform = Transform3{Quat{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    return def;
}

} // namespace

TEST_CASE("3D motion quality defaults to discrete and setter wakes dynamic bodies",
          "[unit][collision][ccd3d]") {
    World3 world;
    Body3Def def = DynamicSphere(0.5F, Vec3{}, Vec3{}, MotionQuality::Discrete);
    const auto added = world.AddBody(def);
    REQUIRE(added.Ok());
    const Body3* body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    REQUIRE(body->motionQuality == MotionQuality::Discrete);

    REQUIRE(world.SetMotionQuality(added.id, MotionQuality::Continuous));
    body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    REQUIRE(body->motionQuality == MotionQuality::Continuous);

    REQUIRE(world.SetBodyAwake(added.id, false));
    body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    REQUIRE_FALSE(body->awake);
    REQUIRE(world.SetMotionQuality(added.id, MotionQuality::Discrete));
    body = world.GetBody(added.id);
    REQUIRE(body != nullptr);
    REQUIRE(body->awake);
    REQUIRE(body->motionQuality == MotionQuality::Discrete);
    REQUIRE_FALSE(world.SetMotionQuality(BodyId{}, MotionQuality::Continuous));
}

TEST_CASE("continuous 3D sphere stops at a thin static wall while discrete tunnels",
          "[unit][collision][ccd3d]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletRadius = 0.05F;

    const auto run = [&material](MotionQuality quality) {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{}));
        REQUIRE(
            world.AddBody(StaticBox(BoxShape(Vec3{kWallHalfWidth, 2.0F, 2.0F}), Vec3{}, material))
                .Ok());
        const auto bullet =
            world.AddBody(DynamicSphere(kBulletRadius, Vec3{-2.0F, 0.0F, 0.0F},
                                        Vec3{kCcd3dSpeed, 0.0F, 0.0F}, quality, material));
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 10; ++step) {
            REQUIRE(world.Step(kCcd3dTestDt));
        }
        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        return *body;
    };

    const Body3 discrete = run(MotionQuality::Discrete);
    REQUIRE(discrete.transform.Translation().x > 1.0F);

    const Body3 continuous = run(MotionQuality::Continuous);
    REQUIRE(continuous.transform.Translation().x + kBulletRadius <=
            -kWallHalfWidth + kCcd3dOverlapTolerance);
    REQUIRE(Near(continuous.transform.Translation().x, -kWallHalfWidth - kBulletRadius,
                 kCcd3dPositionTolerance));
    REQUIRE(Near(continuous.linearVelocity.x, 0.0F, kCcd3dVelocityTolerance));
}

TEST_CASE("continuous 3D box stops at a thin static wall", "[unit][collision][ccd3d]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletHalfWidth = 0.05F;

    World3 world;
    REQUIRE(world.SetGravity(Vec3{}));
    REQUIRE(world.AddBody(StaticBox(BoxShape(Vec3{kWallHalfWidth, 2.0F, 2.0F}), Vec3{}, material))
                .Ok());
    const auto bullet = world.AddBody(
        DynamicBox(Vec3{kBulletHalfWidth, 0.05F, 0.05F}, Vec3{-2.0F, 0.0F, 0.0F},
                   Vec3{kCcd3dSpeed, 0.0F, 0.0F}, MotionQuality::Continuous, material));
    REQUIRE(bullet.Ok());

    for (int step = 0; step < 20; ++step) {
        REQUIRE(world.Step(kCcd3dTestDt));
        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        REQUIRE(body->transform.Translation().x + kBulletHalfWidth <=
                -kWallHalfWidth + kCcd3dOverlapTolerance);
    }
    const Body3* body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near(body->transform.Translation().x, -kWallHalfWidth - kBulletHalfWidth,
                 kCcd3dPositionTolerance));
    REQUIRE(Near(body->linearVelocity.x, 0.0F, kCcd3dVelocityTolerance));
}

TEST_CASE("continuous 3D sphere does not tunnel through a rotated thin wall",
          "[unit][collision][ccd3d]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.015F;
    constexpr Real kBulletRadius = 0.08F;
    constexpr Real kAngle = 0.6F; // ~34 degrees about Z

    const Quat rotation = Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, kAngle);
    const Vec3 wallNormal = rotation.Rotate(Vec3{1.0F, 0.0F, 0.0F});
    const Vec3 start = wallNormal * -2.0F;

    World3 world;
    REQUIRE(world.SetGravity(Vec3{}));
    REQUIRE(world
                .AddBody(StaticBox(BoxShape(Vec3{kWallHalfWidth, 2.0F, 2.0F}), Vec3{}, material,
                                   rotation))
                .Ok());
    const auto bullet = world.AddBody(DynamicSphere(kBulletRadius, start, wallNormal * kCcd3dSpeed,
                                                    MotionQuality::Continuous, material));
    REQUIRE(bullet.Ok());

    for (int step = 0; step < 15; ++step) {
        REQUIRE(world.Step(kCcd3dTestDt));
        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        const Real signedDistance = vectors::Dot(body->transform.Translation(), wallNormal);
        REQUIRE(signedDistance <= -kWallHalfWidth - kBulletRadius + kCcd3dOverlapTolerance);
    }
    const Body3* body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near(vectors::Dot(body->transform.Translation(), wallNormal),
                 -kWallHalfWidth - kBulletRadius, kCcd3dPositionTolerance));
}

TEST_CASE("continuous 3D bullet hits a fast dynamic target with momentum and restitution",
          "[unit][collision][ccd3d]") {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.6F;

    constexpr Real kRadius = 0.25F;
    constexpr Real kSpeed = 120.0F;
    World3 world;
    REQUIRE(world.SetGravity(Vec3{}));
    const auto bullet =
        world.AddBody(DynamicSphere(kRadius, Vec3{-2.0F, 0.0F, 0.0F}, Vec3{kSpeed, 0.0F, 0.0F},
                                    MotionQuality::Continuous, material));
    const auto target = world.AddBody(
        DynamicSphere(kRadius, Vec3{2.0F, 0.0F, 0.0F}, Vec3{}, MotionQuality::Discrete, material));
    REQUIRE(bullet.Ok());
    REQUIRE(target.Ok());

    const float mass = world.GetBody(bullet.id)->mass;
    const Vec3 initialMomentum = Vec3{kSpeed * mass, 0.0F, 0.0F};
    for (int step = 0; step < 12; ++step) {
        REQUIRE(world.Step(kCcd3dTestDt));
    }
    const Body3* bulletBody = world.GetBody(bullet.id);
    const Body3* targetBody = world.GetBody(target.id);
    REQUIRE(bulletBody != nullptr);
    REQUIRE(targetBody != nullptr);
    REQUIRE(IsFiniteBody(*bulletBody));
    REQUIRE(IsFiniteBody(*targetBody));

    const Vec3 finalMomentum = bulletBody->linearVelocity * bulletBody->mass +
                               targetBody->linearVelocity * targetBody->mass;
    const Real expectedBullet = 0.5F * (1.0F - material.restitution) * kSpeed;
    const Real expectedTarget = 0.5F * (1.0F + material.restitution) * kSpeed;
    REQUIRE(Near(bulletBody->linearVelocity.x, expectedBullet, kCcd3dVelocityTolerance));
    REQUIRE(Near(targetBody->linearVelocity.x, expectedTarget, kCcd3dVelocityTolerance));
    REQUIRE(Near(finalMomentum.x, initialMomentum.x, 2.0E-1F));
    REQUIRE(bulletBody->transform.Translation().x < targetBody->transform.Translation().x);
}

TEST_CASE("continuous 3D bullet is caught by a thin moving kinematic wall",
          "[unit][collision][ccd3d]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletRadius = 0.05F;
    constexpr Real kBulletSpeed = 110.0F;
    constexpr Real kWallSpeed = -30.0F;

    World3 world;
    REQUIRE(world.SetGravity(Vec3{}));
    const auto wall = world.AddBody(KinematicBox(BoxShape(Vec3{kWallHalfWidth, 2.0F, 2.0F}), Vec3{},
                                                 Vec3{kWallSpeed, 0.0F, 0.0F}, material));
    const auto bullet = world.AddBody(DynamicSphere(kBulletRadius, Vec3{-1.5F, 0.0F, 0.0F},
                                                    Vec3{kBulletSpeed, 0.0F, 0.0F},
                                                    MotionQuality::Continuous, material));
    REQUIRE(wall.Ok());
    REQUIRE(bullet.Ok());

    for (int step = 0; step < 30; ++step) {
        REQUIRE(world.Step(kCcd3dTestDt));
        const Body3* bulletBody = world.GetBody(bullet.id);
        const Body3* wallBody = world.GetBody(wall.id);
        REQUIRE(bulletBody != nullptr);
        REQUIRE(wallBody != nullptr);
        REQUIRE(IsFiniteBody(*bulletBody));
        REQUIRE(IsFiniteBody(*wallBody));
        const Real wallLeftFace = wallBody->transform.Translation().x - kWallHalfWidth;
        REQUIRE(bulletBody->transform.Translation().x + kBulletRadius <=
                wallLeftFace + kCcd3dOverlapTolerance);
    }
    const Body3* bulletBody = world.GetBody(bullet.id);
    REQUIRE(bulletBody != nullptr);
    REQUIRE(Near(bulletBody->linearVelocity.x, kWallSpeed, kCcd3dVelocityTolerance));
}

TEST_CASE("two continuous 3D fast bodies collide without passing through each other",
          "[unit][collision][ccd3d]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kRadius = 0.15F;
    constexpr Real kSpeed = 130.0F;

    World3 world;
    REQUIRE(world.SetGravity(Vec3{}));
    const auto bodyA =
        world.AddBody(DynamicSphere(kRadius, Vec3{-2.0F, 0.0F, 0.0F}, Vec3{kSpeed, 0.0F, 0.0F},
                                    MotionQuality::Continuous, material));
    const auto bodyB =
        world.AddBody(DynamicSphere(kRadius, Vec3{2.0F, 0.0F, 0.0F}, Vec3{-kSpeed, 0.0F, 0.0F},
                                    MotionQuality::Continuous, material));
    REQUIRE(bodyA.Ok());
    REQUIRE(bodyB.Ok());

    for (int step = 0; step < 10; ++step) {
        REQUIRE(world.Step(kCcd3dTestDt));
        const Body3* first = world.GetBody(bodyA.id);
        const Body3* second = world.GetBody(bodyB.id);
        REQUIRE(first != nullptr);
        REQUIRE(second != nullptr);
        REQUIRE(IsFiniteBody(*first));
        REQUIRE(IsFiniteBody(*second));
        REQUIRE((second->transform.Translation() - first->transform.Translation()).Length() >=
                2.0F * kRadius - kCcd3dOverlapTolerance);
    }
    const Body3* first = world.GetBody(bodyA.id);
    const Body3* second = world.GetBody(bodyB.id);
    REQUIRE(first != nullptr);
    REQUIRE(second != nullptr);
    REQUIRE(first->transform.Translation().x < second->transform.Translation().x);
    REQUIRE(Near(first->linearVelocity.x, 0.0F, kCcd3dVelocityTolerance));
    REQUIRE(Near(second->linearVelocity.x, 0.0F, kCcd3dVelocityTolerance));
}

TEST_CASE("continuous 3D sweep covers capsule and convex hull shapes", "[unit][collision][ccd3d]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;

    const Shape3 capsule = MakeCapsule(0.08F, 0.3F).shape;
    const std::array<Vec3, 8> cubePoints = {Vec3{-0.1F, -0.1F, -0.1F}, Vec3{0.1F, -0.1F, -0.1F},
                                            Vec3{-0.1F, 0.1F, -0.1F},  Vec3{0.1F, 0.1F, -0.1F},
                                            Vec3{-0.1F, -0.1F, 0.1F},  Vec3{0.1F, -0.1F, 0.1F},
                                            Vec3{-0.1F, 0.1F, 0.1F},   Vec3{0.1F, 0.1F, 0.1F}};
    const Shape3 hull = MakeConvexHull(cubePoints).shape;
    const Shape3 shapes[2] = {capsule, hull};

    for (const Shape3& shape : shapes) {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{}));
        REQUIRE(
            world.AddBody(StaticBox(BoxShape(Vec3{kWallHalfWidth, 2.0F, 2.0F}), Vec3{}, material))
                .Ok());
        Body3Def bulletDef{};
        bulletDef.type = BodyType::Dynamic;
        bulletDef.shape = shape;
        bulletDef.transform = Transform3{Quat{}, Vec3{-2.0F, 0.0F, 0.0F}};
        bulletDef.linearVelocity = Vec3{kCcd3dSpeed, 0.0F, 0.0F};
        bulletDef.density = 1.0F;
        bulletDef.material = material;
        bulletDef.motionQuality = MotionQuality::Continuous;
        const auto bullet = world.AddBody(bulletDef);
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 10; ++step) {
            REQUIRE(world.Step(kCcd3dTestDt));
        }
        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        REQUIRE(body->transform.Translation().x < 0.0F);
        REQUIRE(Near(body->linearVelocity.x, 0.0F, kCcd3dVelocityTolerance));
    }
}

TEST_CASE("continuous 3D sweep ignores sensors and filtered-out walls",
          "[unit][collision][ccd3d]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletRadius = 0.05F;
    constexpr Real kSpeed = 100.0F;

    const auto run = [&material](bool sensor, bool filterOut) {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{}));
        Body3Def wallDef = StaticBox(BoxShape(Vec3{kWallHalfWidth, 2.0F, 2.0F}), Vec3{}, material);
        wallDef.isSensor = sensor;
        if (filterOut) {
            CollisionFilter filter{};
            filter.maskBits = 0U;
            wallDef.filter = filter;
        }
        REQUIRE(world.AddBody(wallDef).Ok());
        const auto bullet = world.AddBody(DynamicSphere(kBulletRadius, Vec3{-2.0F, 0.0F, 0.0F},
                                                        Vec3{kSpeed, 0.0F, 0.0F},
                                                        MotionQuality::Continuous, material));
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 8; ++step) {
            REQUIRE(world.Step(kCcd3dTestDt));
        }
        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        return *body;
    };

    REQUIRE(run(true, false).transform.Translation().x > 1.0F);
    REQUIRE(run(false, true).transform.Translation().x > 1.0F);
}
