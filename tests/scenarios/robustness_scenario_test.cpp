#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <vectors/collision/contact_manifold.hpp>
#include <vectors/collision/shapes.hpp>
#include <vectors/collision/shapes3d.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/dynamics/body3.hpp>
#include <vectors/dynamics/body_type.hpp>
#include <vectors/dynamics/material.hpp>
#include <vectors/math/quat.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/transform3.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/math/vec3.hpp>
#include <vectors/world/world.hpp>
#include <vectors/world/world3.hpp>

#include "near.hpp"

namespace {

using vectors::Body;
using vectors::Body3;
using vectors::Body3Def;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::ContactView;
using vectors::ContactView3;
using vectors::MakeBox;
using vectors::MakeBox3;
using vectors::MakeCircle;
using vectors::MakeSphere;
using vectors::Material;
using vectors::MotionQuality;
using vectors::Quat;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::Shape3;
using vectors::Transform2;
using vectors::Transform3;
using vectors::Vec2;
using vectors::Vec3;
using vectors::World;
using vectors::World3;
using vectors::WorldStats;
using vectors::tests::Near;

constexpr Real kScenarioDt = 1.0F / 60.0F;
constexpr Real kWallPositionTolerance = 5.0E-3F;
constexpr Real kWallCrossingTolerance = 5.0E-3F;
constexpr Real kVelocityTolerance = 2.0E-2F;
constexpr Real kElasticSpeedTolerance = 0.15F;
constexpr Real kStackPenetrationTolerance = 0.02F;
constexpr Real kStackVelocityTolerance = 0.05F;
constexpr Real kStackDriftTolerance = 0.05F;
constexpr Real kStackHeightTolerance = 0.05F;
constexpr Real kWallHalfWidth = 0.01F;
constexpr Real kBulletRadius = 0.05F;
constexpr int kStackBoxCount = 20;
constexpr int kStackSteps = 600;
constexpr Real kStack3dPenetrationTolerance = 0.08F;
constexpr Real kStack3dDriftTolerance = 0.25F;
constexpr Real kStack3dMinimumCenterY = 0.40F;
constexpr int kStack3dBoxCount = 10;
constexpr int kStack3dSteps = 30 * 60;

bool IsFiniteVec(const Vec2& value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

bool IsFiniteBody(const Body& body) {
    return IsFiniteVec(body.transform.Translation()) &&
           std::isfinite(body.transform.Rotation().Cos()) &&
           std::isfinite(body.transform.Rotation().Sin()) && IsFiniteVec(body.linearVelocity) &&
           std::isfinite(body.angularVelocity);
}

bool IsFiniteVec3(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool IsFiniteBody3(const Body3& body) {
    const Quat rotation = body.transform.Rotation();
    return IsFiniteVec3(body.transform.Translation()) && std::isfinite(rotation.w) &&
           std::isfinite(rotation.x) && std::isfinite(rotation.y) && std::isfinite(rotation.z) &&
           IsFiniteVec3(body.linearVelocity) && IsFiniteVec3(body.angularVelocity);
}

Body3Def StaticBox3(const Shape3& shape, const Vec3& position, const Material& material = {},
                    const Quat& rotation = Quat{}) {
    Body3Def def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform3{rotation, position};
    def.density = 1.0F;
    def.material = material;
    return def;
}

Body3Def DynamicSphere3(const Shape3& shape, const Vec3& position, const Vec3& velocity,
                        MotionQuality quality, const Material& material = {}) {
    Body3Def def{};
    def.type = BodyType::Dynamic;
    def.shape = shape;
    def.transform = Transform3{Quat{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    def.motionQuality = quality;
    return def;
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

BodyDef DynamicCircle(const Shape& shape, const Vec2& position, const Vec2& velocity,
                      MotionQuality quality, const Material& material = {}) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    def.motionQuality = quality;
    return def;
}

Material NonElasticMaterial() {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;
    return material;
}

} // namespace

TEST_CASE("continuous bullet stops at thin static walls across speed regimes",
          "[scenarios][robustness][ccd]") {
    const Material material = NonElasticMaterial();
    const std::array<Real, 4> speeds{30.0F, 60.0F, 120.0F, 300.0F};
    for (const Real speed : speeds) {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        REQUIRE(
            world
                .AddBody(StaticBox(MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, material))
                .Ok());
        const auto bullet =
            world.AddBody(DynamicCircle(MakeCircle(kBulletRadius).shape, Vec2{-2.0F, 0.0F},
                                        Vec2{speed, 0.0F}, MotionQuality::Continuous, material));
        REQUIRE(bullet.Ok());

        for (int step = 0; step < 30; ++step) {
            REQUIRE(world.Step(kScenarioDt));
            const Body* body = world.GetBody(bullet.id);
            REQUIRE(body != nullptr);
            REQUIRE(IsFiniteBody(*body));
            REQUIRE(body->transform.Translation().x + kBulletRadius <=
                    -kWallHalfWidth + kWallCrossingTolerance);
        }

        const Body* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(Near(body->transform.Translation().x, -kWallHalfWidth - kBulletRadius,
                     kWallPositionTolerance));
        REQUIRE(Near(body->linearVelocity.x, 0.0F, kVelocityTolerance));
    }
}

TEST_CASE("discrete baseline tunnels through a thin wall while continuous catches it",
          "[scenarios][robustness][ccd]") {
    const Material material = NonElasticMaterial();

    const auto run = [&material](MotionQuality quality) {
        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        REQUIRE(
            world
                .AddBody(StaticBox(MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, material))
                .Ok());
        const auto bullet =
            world.AddBody(DynamicCircle(MakeCircle(kBulletRadius).shape, Vec2{-0.5F, 0.0F},
                                        Vec2{120.0F, 0.0F}, quality, material));
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 10; ++step) {
            REQUIRE(world.Step(kScenarioDt));
        }
        const Body* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        return *body;
    };

    const Body discrete = run(MotionQuality::Discrete);
    REQUIRE(discrete.transform.Translation().x > 1.0F);
    const Body continuous = run(MotionQuality::Continuous);
    REQUIRE(continuous.transform.Translation().x < 0.0F);
    REQUIRE(Near(continuous.transform.Translation().x, -kWallHalfWidth - kBulletRadius,
                 kWallPositionTolerance));
}

TEST_CASE("high-speed elastic continuous collision reflects restitution edge",
          "[scenarios][robustness][ccd]") {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 1.0F;
    constexpr Real kSpeed = 100.0F;

    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    REQUIRE(
        world.AddBody(StaticBox(MakeBox(kWallHalfWidth, 2.0F).shape, Vec2{0.0F, 0.0F}, material))
            .Ok());
    const auto bullet =
        world.AddBody(DynamicCircle(MakeCircle(kBulletRadius).shape, Vec2{-1.0F, 0.0F},
                                    Vec2{kSpeed, 0.0F}, MotionQuality::Continuous, material));
    REQUIRE(bullet.Ok());

    REQUIRE(world.Step(kScenarioDt));
    const Body* body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(Near(body->transform.Translation().x, -kWallHalfWidth - kBulletRadius,
                 kWallPositionTolerance));

    REQUIRE(world.Step(kScenarioDt));
    body = world.GetBody(bullet.id);
    REQUIRE(body != nullptr);
    REQUIRE(IsFiniteBody(*body));
    REQUIRE(body->transform.Translation().x < -kWallHalfWidth - kBulletRadius);
    REQUIRE(Near(body->linearVelocity.x, -kSpeed, kElasticSpeedTolerance));
}

TEST_CASE("twenty-box stack remains stable for ten simulated seconds",
          "[scenarios][robustness][stack]") {
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;

    REQUIRE(world.AddBody(StaticBox(MakeBox(10.0F, 0.5F).shape, Vec2{0.0F, 0.0F}, material)).Ok());
    std::array<BodyId, kStackBoxCount> boxes{};
    for (int i = 0; i < kStackBoxCount; ++i) {
        BodyDef def =
            DynamicCircle(MakeBox(0.5F, 0.5F).shape, Vec2{0.0F, 1.0F + static_cast<Real>(i)},
                          Vec2{}, MotionQuality::Discrete, material);
        const auto added = world.AddBody(def);
        REQUIRE(added.Ok());
        boxes[static_cast<std::size_t>(i)] = added.id;
    }

    for (int step = 0; step < kStackSteps; ++step) {
        REQUIRE(world.Step(kScenarioDt));
        for (const Body& body : world.Bodies()) {
            if (body.active) {
                REQUIRE(IsFiniteBody(body));
            }
        }
    }

    if (world.Stats().sleepingBodies > 0U) {
        REQUIRE(world.SetBodyAwake(boxes[0], true));
        REQUIRE(world.Step(kScenarioDt));
    }

    Real maxPenetration = 0.0F;
    for (const ContactView& contact : world.Contacts()) {
        for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
            maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
        }
    }
    REQUIRE(maxPenetration <= kStackPenetrationTolerance);

    Real maxVelocity = 0.0F;
    Real maxDrift = 0.0F;
    for (const BodyId id : boxes) {
        const Body* body = world.GetBody(id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody(*body));
        maxVelocity = std::max(maxVelocity, body->linearVelocity.Length());
        maxDrift = std::max(maxDrift, std::fabs(body->transform.Translation().x));
    }
    REQUIRE(maxVelocity <= kStackVelocityTolerance);
    REQUIRE(maxDrift <= kStackDriftTolerance);

    const Body* top = world.GetBody(boxes[kStackBoxCount - 1]);
    REQUIRE(top != nullptr);
    REQUIRE(Near(top->transform.Translation().y, static_cast<Real>(kStackBoxCount),
                 kStackHeightTolerance));

    const WorldStats stats = world.Stats();
    REQUIRE((stats.solvedContactConstraints > 0U || stats.sleepingBodies == kStackBoxCount));
}

TEST_CASE("3D continuous bullets stop at thin static walls across speed regimes",
          "[scenarios][robustness][ccd][3d]") {
    const Material material = NonElasticMaterial();
    const Shape3 wallShape = MakeBox3(Vec3{0.01F, 2.0F, 2.0F}).shape;
    const Shape3 sphereShape = MakeSphere(0.05F).shape;

    for (const Real speed : {20.0F, 80.0F, 250.0F, 600.0F}) {
        CAPTURE(speed);
        World3 world;
        REQUIRE(world.SetGravity(Vec3{}));
        REQUIRE(world.AddBody(StaticBox3(wallShape, Vec3{}, material)).Ok());
        const auto bullet = world.AddBody(DynamicSphere3(sphereShape, Vec3{-1.0F, 0.0F, 0.0F},
                                                         Vec3{speed, 0.0F, 0.0F},
                                                         MotionQuality::Continuous, material));
        REQUIRE(bullet.Ok());

        for (int step = 0; step < 60; ++step) {
            REQUIRE(world.Step(kScenarioDt));
            const Body3* body = world.GetBody(bullet.id);
            REQUIRE(body != nullptr);
            REQUIRE(IsFiniteBody3(*body));
            REQUIRE(body->transform.Translation().x + 0.05F <= -0.01F + kWallCrossingTolerance);
        }

        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(Near(body->transform.Translation().x, -0.01F - 0.05F, kWallPositionTolerance));
        REQUIRE(Near(body->linearVelocity.x, 0.0F, kVelocityTolerance));
    }
}

TEST_CASE("3D discrete bullet tunnels through a thin wall while continuous catches it",
          "[scenarios][robustness][ccd][3d]") {
    const Material material = NonElasticMaterial();
    const Shape3 wallShape = MakeBox3(Vec3{0.01F, 2.0F, 2.0F}).shape;
    const Shape3 sphereShape = MakeSphere(0.05F).shape;

    const auto run = [&](MotionQuality quality, Real& finalX, bool& contactSeen) {
        World3 world;
        REQUIRE(world.SetGravity(Vec3{}));
        REQUIRE(world.AddBody(StaticBox3(wallShape, Vec3{}, material)).Ok());
        const auto bullet = world.AddBody(DynamicSphere3(
            sphereShape, Vec3{-1.0F, 0.0F, 0.0F}, Vec3{200.0F, 0.0F, 0.0F}, quality, material));
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 30; ++step) {
            REQUIRE(world.Step(kScenarioDt));
            if (!world.Contacts().empty()) {
                contactSeen = true;
            }
        }
        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        finalX = body->transform.Translation().x;
    };

    Real discreteX = 0.0F;
    bool discreteContact = false;
    run(MotionQuality::Discrete, discreteX, discreteContact);
    Real continuousX = 0.0F;
    bool continuousContact = false;
    run(MotionQuality::Continuous, continuousX, continuousContact);

    REQUIRE(discreteX > 1.0F);
    REQUIRE_FALSE(discreteContact);
    REQUIRE(continuousX <= -0.01F);
    REQUIRE(continuousContact);
    REQUIRE(Near(continuousX, -0.01F - 0.05F, kWallPositionTolerance));
}

TEST_CASE("3D continuous fast sphere hits a dynamic target without tunneling",
          "[scenarios][robustness][ccd][3d]") {
    const Material material = NonElasticMaterial();
    constexpr Real kFastBulletRadius = 0.1F;
    constexpr Real kTargetRadius = 0.2F;
    constexpr Real kSpeed = 150.0F;
    World3 world;
    REQUIRE(world.SetGravity(Vec3{}));
    const auto bullet = world.AddBody(
        DynamicSphere3(MakeSphere(kFastBulletRadius).shape, Vec3{-2.0F, 0.0F, 0.0F},
                       Vec3{kSpeed, 0.0F, 0.0F}, MotionQuality::Continuous, material));
    const auto target =
        world.AddBody(DynamicSphere3(MakeSphere(kTargetRadius).shape, Vec3{2.0F, 0.0F, 0.0F},
                                     Vec3{}, MotionQuality::Discrete, material));
    REQUIRE(bullet.Ok());
    REQUIRE(target.Ok());
    const Body3* initialBullet = world.GetBody(bullet.id);
    const Body3* initialTarget = world.GetBody(target.id);
    REQUIRE(initialBullet != nullptr);
    REQUIRE(initialTarget != nullptr);
    const Real bulletMass = initialBullet->mass;
    const Real targetMass = initialTarget->mass;
    const Real initialMomentum = bulletMass * kSpeed;
    const Real minimumSeparation = kFastBulletRadius + kTargetRadius;

    bool contactSeen = false;
    for (int step = 0; step < 30; ++step) {
        REQUIRE(world.Step(kScenarioDt));
        const Body3* bulletBody = world.GetBody(bullet.id);
        const Body3* targetBody = world.GetBody(target.id);
        REQUIRE(bulletBody != nullptr);
        REQUIRE(targetBody != nullptr);
        REQUIRE(IsFiniteBody3(*bulletBody));
        REQUIRE(IsFiniteBody3(*targetBody));
        const Vec3 separation =
            targetBody->transform.Translation() - bulletBody->transform.Translation();
        REQUIRE(separation.Length() >= minimumSeparation - kWallCrossingTolerance);
        REQUIRE(targetBody->transform.Translation().x > bulletBody->transform.Translation().x);
        if (!world.Contacts().empty()) {
            contactSeen = true;
        }
    }

    const Body3* bulletBody = world.GetBody(bullet.id);
    const Body3* targetBody = world.GetBody(target.id);
    REQUIRE(bulletBody != nullptr);
    REQUIRE(targetBody != nullptr);
    REQUIRE(contactSeen);
    REQUIRE(targetBody->linearVelocity.x > 1.0F);
    const Real finalMomentum =
        bulletMass * bulletBody->linearVelocity.x + targetMass * targetBody->linearVelocity.x;
    REQUIRE(std::fabs(finalMomentum - initialMomentum) <= 0.05F * std::fabs(initialMomentum));
    REQUIRE(std::fabs(targetBody->linearVelocity.x - bulletBody->linearVelocity.x) <= 0.1F);
}

TEST_CASE("3D continuous sphere stops at rotated thin walls", "[scenarios][robustness][ccd][3d]") {
    const Material material = NonElasticMaterial();
    const Shape3 wallShape = MakeBox3(Vec3{0.01F, 1.5F, 1.5F}).shape;
    const Shape3 sphereShape = MakeSphere(0.06F).shape;

    struct Orientation {
        Vec3 axis;
        Real angle;
    };
    const std::array<Orientation, 4> orientations = {
        Orientation{Vec3{0.0F, 1.0F, 0.0F}, 0.5F}, Orientation{Vec3{1.0F, 0.0F, 0.0F}, 0.8F},
        Orientation{Vec3{0.3F, 0.8F, 0.5F}, 1.1F}, Orientation{Vec3{0.0F, 0.5F, 1.0F}, -0.7F}};

    for (const Orientation& orientation : orientations) {
        CAPTURE(orientation.axis.x, orientation.axis.y, orientation.axis.z, orientation.angle);
        const Quat rotation = Quat::FromAxisAngle(orientation.axis, orientation.angle).Normalized();
        const Vec3 normal = rotation.Rotate(Vec3{1.0F, 0.0F, 0.0F});
        World3 world;
        REQUIRE(world.SetGravity(Vec3{}));
        REQUIRE(world.AddBody(StaticBox3(wallShape, Vec3{}, material, rotation)).Ok());
        const auto bullet = world.AddBody(DynamicSphere3(
            sphereShape, normal * -2.0F, normal * 220.0F, MotionQuality::Continuous, material));
        REQUIRE(bullet.Ok());
        for (int step = 0; step < 45; ++step) {
            REQUIRE(world.Step(kScenarioDt));
            const Body3* body = world.GetBody(bullet.id);
            REQUIRE(body != nullptr);
            REQUIRE(IsFiniteBody3(*body));
            REQUIRE(vectors::Dot(body->transform.Translation(), normal) <=
                    -0.01F - 0.06F + kWallCrossingTolerance);
        }
        const Body3* body = world.GetBody(bullet.id);
        REQUIRE(body != nullptr);
        REQUIRE(Near(vectors::Dot(body->transform.Translation(), normal), -0.07F,
                     kWallPositionTolerance));
    }
}

TEST_CASE("3D ten-box stack remains stable for thirty simulated seconds",
          "[scenarios][robustness][stack][3d]") {
    World3 world;
    REQUIRE(world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.0F;
    REQUIRE(world
                .AddBody(StaticBox3(MakeBox3(Vec3{6.0F, 0.5F, 6.0F}).shape, Vec3{0.0F, -0.5F, 0.0F},
                                    floorMaterial))
                .Ok());
    const Shape3 boxShape = MakeBox3(Vec3{0.45F, 0.45F, 0.45F}).shape;
    std::array<BodyId, kStack3dBoxCount> boxes{};
    for (int i = 0; i < kStack3dBoxCount; ++i) {
        Body3Def def{};
        def.type = BodyType::Dynamic;
        def.shape = boxShape;
        def.transform = Transform3{Quat{}, Vec3{0.0F, 0.46F + static_cast<Real>(i) * 0.92F, 0.0F}};
        def.density = 1.0F;
        def.material = boxMaterial;
        const auto added = world.AddBody(def);
        REQUIRE(added.Ok());
        boxes[static_cast<std::size_t>(i)] = added.id;
    }

    Real maxPenetration = 0.0F;
    for (int step = 0; step < kStack3dSteps; ++step) {
        REQUIRE(world.Step(kScenarioDt));
        for (const Body3& body : world.Bodies()) {
            if (body.active) {
                REQUIRE(IsFiniteBody3(body));
            }
        }
        for (const ContactView3& contact : world.Contacts()) {
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
            }
        }
    }

    REQUIRE(maxPenetration <= kStack3dPenetrationTolerance);
    Real maxDrift = 0.0F;
    Real minCenterY = 1.0e9F;
    for (const BodyId id : boxes) {
        const Body3* body = world.GetBody(id);
        REQUIRE(body != nullptr);
        REQUIRE(IsFiniteBody3(*body));
        const Vec3 position = body->transform.Translation();
        maxDrift = std::max(maxDrift, std::max(std::fabs(position.x), std::fabs(position.z)));
        minCenterY = std::min(minCenterY, position.y);
        REQUIRE(body->linearVelocity.Length() <= kStackVelocityTolerance);
    }
    REQUIRE(maxDrift <= kStack3dDriftTolerance);
    REQUIRE(minCenterY >= kStack3dMinimumCenterY);
    const WorldStats stats = world.Stats();
    REQUIRE(stats.sleepingBodies == static_cast<std::uint32_t>(kStack3dBoxCount));
    REQUIRE(stats.awakeBodies == 0U);
    REQUIRE(stats.solvedContactConstraints == 0U);
}
