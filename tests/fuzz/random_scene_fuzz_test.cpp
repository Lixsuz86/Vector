#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <vectors/collision/shapes.hpp>
#include <vectors/collision/shapes3d.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/dynamics/body3.hpp>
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

#include "deterministic_rng.hpp"
#include "near.hpp"
#include "random_scene.hpp"
#include "random_scene3d.hpp"
#include "state_hash.hpp"

namespace {

using vectors::Body;
using vectors::Body3;
using vectors::Body3Def;
using vectors::BodyDef;
using vectors::BodyType;
using vectors::MakeBox;
using vectors::MakeBox3;
using vectors::MakeCircle;
using vectors::MakeSphere;
using vectors::Material;
using vectors::MotionQuality;
using vectors::Quat;
using vectors::Real;
using vectors::Rot2;
using vectors::Transform2;
using vectors::Transform3;
using vectors::Vec2;
using vectors::Vec3;
using vectors::World;
using vectors::World3;
using vectors::examples::BuildRandomScene;
using vectors::examples::BuildRandomScene3D;
using vectors::examples::DeterministicRng;
using vectors::examples::RandomScene3DOptions;
using vectors::examples::RandomSceneOptions;
using vectors::examples::WorldStateHash;
using vectors::tests::Near;

constexpr Real kFuzzDt = 1.0F / 60.0F;
constexpr Real kFuzzWallTolerance = 5.0E-3F;
constexpr std::uint64_t kReplaySeed = 0x5EEDF0227A110001ULL;
constexpr std::uint64_t kBoundSeed = 0x51A7E500C0FFEE01ULL;
constexpr std::uint64_t kCcdSeed = 0xC0FFEE123456789AULL;

bool IsFiniteVec(const Vec2& value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

bool IsFiniteBody(const Body& body) {
    return IsFiniteVec(body.transform.Translation()) &&
           std::isfinite(body.transform.Rotation().Cos()) &&
           std::isfinite(body.transform.Rotation().Sin()) && IsFiniteVec(body.linearVelocity) &&
           std::isfinite(body.angularVelocity);
}

bool BodiesFinite(const World& world) {
    for (const Body& body : world.Bodies()) {
        if (body.active && !IsFiniteBody(body)) {
            return false;
        }
    }
    return true;
}

std::uint64_t SceneSeed(std::uint64_t baseSeed, int index) {
    return baseSeed + static_cast<std::uint64_t>(index) * 0x9E3779B97F4A7C15ULL;
}

struct RandomSceneResult {
    bool ok = true;
    std::uint64_t hash = 0U;
};

RandomSceneResult RunRandomScene(std::uint64_t seed, int steps, const RandomSceneOptions& options) {
    RandomSceneResult result{};
    World world;
    DeterministicRng rng(seed);
    if (!BuildRandomScene(world, rng, options)) {
        result.ok = false;
        return result;
    }
    for (int step = 0; step < steps; ++step) {
        if (!world.Step(kFuzzDt) || !BodiesFinite(world)) {
            result.ok = false;
            return result;
        }
    }
    result.hash = WorldStateHash(world);
    return result;
}

} // namespace

TEST_CASE("seeded random scenes replay to identical state hashes", "[fuzz][determinism]") {
    RandomSceneOptions options{};
    options.includeSensors = true;
    for (int index = 0; index < 5; ++index) {
        const std::uint64_t seed = SceneSeed(kReplaySeed, index);
        const RandomSceneResult first = RunRandomScene(seed, 60, options);
        const RandomSceneResult second = RunRandomScene(seed, 60, options);
        REQUIRE(first.ok);
        REQUIRE(second.ok);
        REQUIRE(first.hash == second.hash);
    }
}

TEST_CASE("seeded random scenes stay finite and bounded", "[fuzz][robustness]") {
    RandomSceneOptions options{};
    options.includeSensors = true;
    constexpr Real kPositionBound = 100.0F;
    constexpr Real kSpeedBound = 100.0F;
    constexpr Real kAngularBound = 100.0F;

    for (int sceneIndex = 0; sceneIndex < 30; ++sceneIndex) {
        const std::uint64_t seed = SceneSeed(kBoundSeed, sceneIndex);
        World world;
        DeterministicRng rng(seed);
        REQUIRE(BuildRandomScene(world, rng, options));
        for (int step = 0; step < 60; ++step) {
            REQUIRE(world.Step(kFuzzDt));
            for (const Body& body : world.Bodies()) {
                if (!body.active) {
                    continue;
                }
                REQUIRE(IsFiniteBody(body));
                const Vec2 position = body.transform.Translation();
                REQUIRE(std::max(std::fabs(position.x), std::fabs(position.y)) <= kPositionBound);
                REQUIRE(body.linearVelocity.Length() <= kSpeedBound);
                REQUIRE(std::fabs(body.angularVelocity) <= kAngularBound);
            }
        }
    }
}

TEST_CASE("seeded continuous bullets never tunnel through thin static walls", "[fuzz][ccd]") {
    DeterministicRng rng(kCcdSeed);
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;

    const auto unit = [&rng]() noexcept { return static_cast<Real>(rng.NextUnitDouble()); };

    for (int trial = 0; trial < 30; ++trial) {
        const Real speed = 60.0F + 240.0F * unit();
        const Real radius = 0.03F + 0.05F * unit();
        const Real wallHalfWidth = 0.005F + 0.015F * unit();
        const Real wallHalfHeight = 1.0F + 2.0F * unit();
        const Real startX = -(0.5F + 2.0F * unit());

        World world;
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        BodyDef wall{};
        wall.type = BodyType::Static;
        wall.shape = MakeBox(wallHalfWidth, wallHalfHeight).shape;
        wall.transform = Transform2{Rot2{}, Vec2{0.0F, 0.0F}};
        wall.density = 1.0F;
        wall.material = material;
        REQUIRE(world.AddBody(wall).Ok());

        BodyDef bullet{};
        bullet.type = BodyType::Dynamic;
        bullet.shape = MakeCircle(radius).shape;
        bullet.transform = Transform2{Rot2{}, Vec2{startX, 0.0F}};
        bullet.linearVelocity = Vec2{speed, 0.0F};
        bullet.density = 1.0F;
        bullet.material = material;
        bullet.motionQuality = MotionQuality::Continuous;
        const auto added = world.AddBody(bullet);
        REQUIRE(added.Ok());

        for (int step = 0; step < 15; ++step) {
            REQUIRE(world.Step(kFuzzDt));
            const Body* body = world.GetBody(added.id);
            REQUIRE(body != nullptr);
            REQUIRE(IsFiniteBody(*body));
            REQUIRE(body->transform.Translation().x + radius <=
                    -wallHalfWidth + kFuzzWallTolerance);
        }

        const Body* body = world.GetBody(added.id);
        REQUIRE(body != nullptr);
        REQUIRE(Near(body->transform.Translation().x, -wallHalfWidth - radius, kFuzzWallTolerance));
    }
}

namespace {

constexpr std::uint64_t kReplaySeed3D = 0x5EEDF03D227A1101ULL;
constexpr std::uint64_t kBoundSeed3D = 0x51A7E53DC0FFEE01ULL;
constexpr std::uint64_t kCcdSeed3D = 0xC0FFEE3D12345678ULL;

bool IsFiniteVec3(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool IsFiniteBody3(const Body3& body) {
    const Quat rotation = body.transform.Rotation();
    return IsFiniteVec3(body.transform.Translation()) && std::isfinite(rotation.w) &&
           std::isfinite(rotation.x) && std::isfinite(rotation.y) && std::isfinite(rotation.z) &&
           IsFiniteVec3(body.linearVelocity) && IsFiniteVec3(body.angularVelocity);
}

bool BodiesFinite3(const World3& world) {
    for (const Body3& body : world.Bodies()) {
        if (body.active && !IsFiniteBody3(body)) {
            return false;
        }
    }
    return true;
}

struct RandomScene3DResult {
    bool ok = true;
    std::uint64_t hash = 0U;
};

RandomScene3DResult RunRandomScene3D(std::uint64_t seed, int steps,
                                     const RandomScene3DOptions& options) {
    RandomScene3DResult result{};
    World3 world;
    DeterministicRng rng(seed);
    if (!BuildRandomScene3D(world, rng, options)) {
        result.ok = false;
        return result;
    }
    for (int step = 0; step < steps; ++step) {
        if (!world.Step(kFuzzDt) || !BodiesFinite3(world)) {
            result.ok = false;
            return result;
        }
    }
    result.hash = WorldStateHash(world);
    return result;
}

} // namespace

TEST_CASE("seeded random 3D scenes replay to identical state hashes", "[fuzz][determinism][3d]") {
    RandomScene3DOptions options{};
    options.includeSensors = true;
    for (int index = 0; index < 5; ++index) {
        const std::uint64_t seed = SceneSeed(kReplaySeed3D, index);
        const RandomScene3DResult first = RunRandomScene3D(seed, 90, options);
        const RandomScene3DResult second = RunRandomScene3D(seed, 90, options);
        REQUIRE(first.ok);
        REQUIRE(second.ok);
        REQUIRE(first.hash == second.hash);
    }
}

TEST_CASE("seeded random 3D scenes stay finite and bounded", "[fuzz][robustness][3d]") {
    RandomScene3DOptions options{};
    options.includeSensors = true;
    constexpr Real kPositionBound = 100.0F;
    constexpr Real kSpeedBound = 100.0F;
    constexpr Real kAngularBound = 100.0F;

    for (int sceneIndex = 0; sceneIndex < 20; ++sceneIndex) {
        const std::uint64_t seed = SceneSeed(kBoundSeed3D, sceneIndex);
        World3 world;
        DeterministicRng rng(seed);
        REQUIRE(BuildRandomScene3D(world, rng, options));
        for (int step = 0; step < 60; ++step) {
            REQUIRE(world.Step(kFuzzDt));
            for (const Body3& body : world.Bodies()) {
                if (!body.active) {
                    continue;
                }
                REQUIRE(IsFiniteBody3(body));
                const Vec3 position = body.transform.Translation();
                REQUIRE(std::max(std::fabs(position.x),
                                 std::max(std::fabs(position.y), std::fabs(position.z))) <=
                        kPositionBound);
                REQUIRE(body.linearVelocity.Length() <= kSpeedBound);
                REQUIRE(body.angularVelocity.Length() <= kAngularBound);
            }
        }
    }
}

TEST_CASE("seeded continuous 3D spheres never tunnel through rotated thin walls",
          "[fuzz][ccd][3d]") {
    DeterministicRng rng(kCcdSeed3D);
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;

    const auto unit = [&rng]() noexcept { return static_cast<Real>(rng.NextUnitDouble()); };

    for (int trial = 0; trial < 30; ++trial) {
        const Real speed = 80.0F + 220.0F * unit();
        const Real radius = 0.03F + 0.05F * unit();
        const Real wallHalfWidth = 0.005F + 0.015F * unit();
        const Real wallHalfHeight = 1.0F + 2.0F * unit();
        const Real startDistance = 0.5F + 2.0F * unit();
        const Real angle = -1.2F + 2.4F * unit();
        const Vec3 tilt{0.0F, unit() - 0.5F, 1.0F};
        const Quat rotation = Quat::FromAxisAngle(tilt, angle).Normalized();

        INFO("trial " << trial);
        const Vec3 normal = rotation.Rotate(Vec3{1.0F, 0.0F, 0.0F});
        const Vec3 start = normal * -startDistance;

        World3 world;
        REQUIRE(world.SetGravity(Vec3{}));
        Body3Def wall{};
        wall.type = BodyType::Static;
        wall.shape = MakeBox3(Vec3{wallHalfWidth, wallHalfHeight, 2.0F}).shape;
        wall.transform = Transform3{rotation, Vec3{}};
        wall.density = 1.0F;
        wall.material = material;
        REQUIRE(world.AddBody(wall).Ok());

        Body3Def bullet{};
        bullet.type = BodyType::Dynamic;
        bullet.shape = MakeSphere(radius).shape;
        bullet.transform = Transform3{Quat{}, start};
        bullet.linearVelocity = normal * speed;
        bullet.density = 1.0F;
        bullet.material = material;
        bullet.motionQuality = MotionQuality::Continuous;
        const auto added = world.AddBody(bullet);
        REQUIRE(added.Ok());

        for (int step = 0; step < 15; ++step) {
            REQUIRE(world.Step(kFuzzDt));
            const Body3* body = world.GetBody(added.id);
            REQUIRE(body != nullptr);
            REQUIRE(IsFiniteBody3(*body));
            REQUIRE(vectors::Dot(body->transform.Translation(), normal) <=
                    -wallHalfWidth - radius + kFuzzWallTolerance);
        }

        const Body3* body = world.GetBody(added.id);
        REQUIRE(body != nullptr);
        REQUIRE(Near(vectors::Dot(body->transform.Translation(), normal), -wallHalfWidth - radius,
                     kFuzzWallTolerance));
    }
}
