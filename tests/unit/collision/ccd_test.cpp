#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>

#include <vectors/collision/collision_filter.hpp>
#include <vectors/collision/shapes.hpp>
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
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::Material;
using vectors::MotionQuality;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::tests::Near;

constexpr Real kCcdTestDt = 1.0F / 60.0F;
constexpr Real kCcdTestPositionTolerance = 5.0E-3F;
constexpr Real kCcdTestVelocityTolerance = 2.0E-2F;
constexpr Real kCcdTestOverlapTolerance = 5.0E-3F;
constexpr Real kCcdTestSpeed = 120.0F;

bool IsFiniteVec(const Vec2& value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

bool IsFiniteBody(const Body& body) {
    return IsFiniteVec(body.transform.Translation()) &&
           std::isfinite(body.transform.Rotation().Cos()) &&
           std::isfinite(body.transform.Rotation().Sin()) && IsFiniteVec(body.linearVelocity) &&
           std::isfinite(body.angularVelocity);
}

Material FrictionlessZeroRestitution() {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;
    return material;
}

BodyDef StaticBox(const Shape& shape, const Vec2& position, const Material& material = {}) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    def.material = material;
    return def;
}

BodyDef DynamicCircle(Real radius, const Vec2& position, const Vec2& velocity,
                      MotionQuality quality, const Material& material = {}) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = MakeCircle(radius).shape;
    def.transform = Transform2{Rot2{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    def.motionQuality = quality;
    return def;
}

BodyDef DynamicBox(Real halfWidth, Real halfHeight, const Vec2& position, const Vec2& velocity,
                   MotionQuality quality, const Material& material = {}) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = MakeBox(halfWidth, halfHeight).shape;
    def.transform = Transform2{Rot2{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    def.motionQuality = quality;
    return def;
}

BodyDef KinematicBox(const Shape& shape, const Vec2& position, const Vec2& velocity,
                     const Material& material = {}) {
    BodyDef def{};
    def.type = BodyType::Kinematic;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    return def;
}

} // namespace

TEST_CASE("motion quality defaults to discrete and setter wakes dynamic bodies",
          "[unit][collision][ccd]") {
    World world;
    const auto added =
        world.AddBody(DynamicCircle(0.5F, Vec2{0.0F, 0.0F}, Vec2{}, MotionQuality::Discrete));
    REQUIRE(added.Ok());
    const Body* body = world.GetBody(added.id);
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

TEST_CASE("continuous circle stops at a thin static wall while discrete tunnels",
          "[unit][collision][ccd]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletRadius = 0.05F;

    const auto run = [&material](MotionQuality quality) {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        REQUIRE(
            world
                .AddBody(StaticBox(MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, material))
                .Ok());
        const auto bullet = world.AddBody(DynamicCircle(
            kBulletRadius, Vec2{-2.0F, 0.0F}, Vec2{kCcdTestSpeed, 0.0F}, quality, material));
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 10; ++step) {
            REQUIRE(world.Step(kCcdTestDt));
        }
        const Body* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        return *body;
    };

    const Body discrete = run(MotionQuality::Discrete);
    REQUIRE(discrete.transform.Translation().x > 1.0F);

    const Body continuous = run(MotionQuality::Continuous);
    REQUIRE(continuous.transform.Translation().x + kBulletRadius <=
            -kWallHalfWidth + kCcdTestOverlapTolerance);
    REQUIRE(Near(continuous.transform.Translation().x, -kWallHalfWidth - kBulletRadius,
                 kCcdTestPositionTolerance));
    REQUIRE(Near(continuous.linearVelocity.x, 0.0F, kCcdTestVelocityTolerance));
}

TEST_CASE("continuous box stops at a thin static wall without polygon tunneling",
          "[unit][collision][ccd]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletHalfWidth = 0.05F;

    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    REQUIRE(
        world.AddBody(StaticBox(MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, material))
            .Ok());
    const auto bullet =
        world.AddBody(DynamicBox(kBulletHalfWidth, 0.05F, Vec2{-2.0F, 0.0F},
                                 Vec2{kCcdTestSpeed, 0.0F}, MotionQuality::Continuous, material));
    REQUIRE(bullet.Ok());

    for (int step = 0; step < 20; ++step) {
        REQUIRE(world.Step(kCcdTestDt));
        const Body* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        REQUIRE(body->transform.Translation().x + kBulletHalfWidth <=
                -kWallHalfWidth + kCcdTestOverlapTolerance);
    }

    const Body* body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near(body->transform.Translation().x, -kWallHalfWidth - kBulletHalfWidth,
                 kCcdTestPositionTolerance));
    REQUIRE(Near(body->linearVelocity.x, 0.0F, kCcdTestVelocityTolerance));
}

TEST_CASE("continuous bullet is caught by a thin moving kinematic wall", "[unit][collision][ccd]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletRadius = 0.05F;
    constexpr Real kBulletSpeed = 90.0F;
    constexpr Real kWallSpeed = -30.0F;

    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    const auto wall = world.AddBody(KinematicBox(
        MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, Vec2{kWallSpeed, 0.0F}, material));
    const auto bullet =
        world.AddBody(DynamicCircle(kBulletRadius, Vec2{-1.0F, 0.0F}, Vec2{kBulletSpeed, 0.0F},
                                    MotionQuality::Continuous, material));
    REQUIRE(wall.Ok());
    REQUIRE(bullet.Ok());

    for (int step = 0; step < 30; ++step) {
        REQUIRE(world.Step(kCcdTestDt));
        const Body* bulletBody = world.GetBody(bullet.id);
        const Body* wallBody = world.GetBody(wall.id);
        REQUIRE(bulletBody != nullptr);
        REQUIRE(wallBody != nullptr);
        REQUIRE(IsFiniteBody(*bulletBody));
        REQUIRE(IsFiniteBody(*wallBody));
        const Real wallLeftFace = wallBody->transform.Translation().x - kWallHalfWidth;
        REQUIRE(bulletBody->transform.Translation().x + kBulletRadius <=
                wallLeftFace + kCcdTestOverlapTolerance);
    }

    const Body* bulletBody = world.GetBody(bullet.id);
    const Body* wallBody = world.GetBody(wall.id);
    REQUIRE(bulletBody != nullptr);
    REQUIRE(wallBody != nullptr);
    REQUIRE(Near(bulletBody->linearVelocity.x, kWallSpeed, kCcdTestVelocityTolerance));
    REQUIRE(Near(wallBody->linearVelocity.x, kWallSpeed, kCcdTestVelocityTolerance));
}

TEST_CASE("two continuous fast bodies collide without passing through each other",
          "[unit][collision][ccd]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kRadius = 0.1F;
    constexpr Real kSpeed = 130.0F;

    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    const auto bodyA = world.AddBody(DynamicCircle(kRadius, Vec2{-2.0F, 0.0F}, Vec2{kSpeed, 0.0F},
                                                   MotionQuality::Continuous, material));
    const auto bodyB = world.AddBody(DynamicCircle(kRadius, Vec2{2.0F, 0.0F}, Vec2{-kSpeed, 0.0F},
                                                   MotionQuality::Continuous, material));
    REQUIRE(bodyA.Ok());
    REQUIRE(bodyB.Ok());

    for (int step = 0; step < 10; ++step) {
        REQUIRE(world.Step(kCcdTestDt));
        const Body* first = world.GetBody(bodyA.id);
        const Body* second = world.GetBody(bodyB.id);
        REQUIRE(first != nullptr);
        REQUIRE(second != nullptr);
        REQUIRE(IsFiniteBody(*first));
        REQUIRE(IsFiniteBody(*second));
        REQUIRE((second->transform.Translation() - first->transform.Translation()).Length() >=
                2.0F * kRadius - kCcdTestOverlapTolerance);
    }

    const Body* first = world.GetBody(bodyA.id);
    const Body* second = world.GetBody(bodyB.id);
    REQUIRE(first != nullptr);
    REQUIRE(second != nullptr);
    REQUIRE(first->transform.Translation().x < second->transform.Translation().x);
    REQUIRE(Near(first->linearVelocity.x, 0.0F, kCcdTestVelocityTolerance));
    REQUIRE(Near(second->linearVelocity.x, 0.0F, kCcdTestVelocityTolerance));
}

TEST_CASE("continuous elastic bullet reflects from a thin wall without re-triggering sweep",
          "[unit][collision][ccd]") {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 1.0F;

    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletRadius = 0.05F;
    constexpr Real kSpeed = 100.0F;

    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    REQUIRE(
        world.AddBody(StaticBox(MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, material))
            .Ok());
    const auto bullet = world.AddBody(DynamicCircle(
        kBulletRadius, Vec2{-1.0F, 0.0F}, Vec2{kSpeed, 0.0F}, MotionQuality::Continuous, material));
    REQUIRE(bullet.Ok());

    REQUIRE(world.Step(kCcdTestDt));
    const Body* body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near(body->transform.Translation().x, -kWallHalfWidth - kBulletRadius,
                 kCcdTestPositionTolerance));
    REQUIRE(Near(body->linearVelocity.x, kSpeed, kCcdTestVelocityTolerance));

    REQUIRE(world.Step(kCcdTestDt));
    body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(IsFiniteBody(*body));
    REQUIRE(Near(body->linearVelocity.x, -kSpeed, kCcdTestVelocityTolerance));
    const Real bouncedX = body->transform.Translation().x;
    REQUIRE(bouncedX < -kWallHalfWidth - kBulletRadius);

    for (int step = 0; step < 5; ++step) {
        REQUIRE(world.Step(kCcdTestDt));
    }
    body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(IsFiniteBody(*body));
    REQUIRE(body->transform.Translation().x < bouncedX);
    REQUIRE(Near(body->linearVelocity.x, -kSpeed, kCcdTestVelocityTolerance));
}

TEST_CASE("continuous sweep ignores sensors and filtered-out walls", "[unit][collision][ccd]") {
    const Material material = FrictionlessZeroRestitution();
    constexpr Real kWallHalfWidth = 0.01F;
    constexpr Real kBulletRadius = 0.05F;
    constexpr Real kSpeed = 90.0F;

    const auto run = [&material](bool sensor, bool filterOut) {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        BodyDef wallDef =
            StaticBox(MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, material);
        wallDef.isSensor = sensor;
        if (filterOut) {
            CollisionFilter filter{};
            filter.maskBits = 0U;
            wallDef.filter = filter;
        }
        REQUIRE(world.AddBody(wallDef).Ok());
        const auto bullet =
            world.AddBody(DynamicCircle(kBulletRadius, Vec2{-1.0F, 0.0F}, Vec2{kSpeed, 0.0F},
                                        MotionQuality::Continuous, material));
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 4; ++step) {
            REQUIRE(world.Step(kCcdTestDt));
        }
        const Body* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        return *body;
    };

    const Body sensorPass = run(true, false);
    REQUIRE(sensorPass.transform.Translation().x > 1.0F);
    const Body filteredPass = run(false, true);
    REQUIRE(filteredPass.transform.Translation().x > 1.0F);
}
