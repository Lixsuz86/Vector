#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include <vectors/collision/shapes.hpp>
#include <vectors/constraints/joints.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/dynamics/material.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/snapshot.hpp>
#include <vectors/world/world.hpp>

#include "state_hash.hpp"

namespace {

using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyResult;
using vectors::BodyType;
using vectors::DistanceJointDef;
using vectors::kSnapshotFormatVersion;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::Material;
using vectors::PrismaticJointDef;
using vectors::Real;
using vectors::RevoluteJointDef;
using vectors::Rot2;
using vectors::Shape;
using vectors::ShapeResult;
using vectors::SnapshotError;
using vectors::SnapshotLoadResult;
using vectors::Transform2;
using vectors::Vec2;
using vectors::WeldJointDef;
using vectors::World;
using vectors::examples::WorldStateHash;

constexpr Real kDt = 1.0F / 60.0F;

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

BodyDef StaticDef(const Shape& shape, const Vec2& position, Real angle = 0.0F) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2::FromAngle(angle), position};
    def.density = 1.0F;
    return def;
}

BodyDef DynamicDef(const Shape& shape, const Vec2& position, Real angle = 0.0F) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = shape;
    def.transform = Transform2{Rot2::FromAngle(angle), position};
    def.density = 1.0F;
    def.material.friction = 0.5F;
    def.material.restitution = 0.1F;
    return def;
}

void BuildJointScene(World& world) {
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));
    const BodyResult ground = world.AddBody(StaticDef(BoxShape(7.0F, 0.5F), Vec2{0.0F, -0.5F}));
    REQUIRE(ground.Ok());

    const BodyResult anchor = world.AddBody(StaticDef(BoxShape(0.2F, 0.2F), Vec2{-4.0F, 5.0F}));
    REQUIRE(anchor.Ok());
    const BodyResult bob = world.AddBody(DynamicDef(MakeCircle(0.3F).shape, Vec2{-2.5F, 5.0F}));
    REQUIRE(bob.Ok());
    RevoluteJointDef revolute{};
    revolute.bodyA = anchor.id;
    revolute.bodyB = bob.id;
    revolute.localAnchorB = Vec2{-1.5F, 0.0F};
    REQUIRE(world.AddRevoluteJoint(revolute).Ok());

    const BodyResult chainAnchor = world.AddBody(StaticDef(BoxShape(0.2F, 0.2F), Vec2{2.0F, 5.0F}));
    REQUIRE(chainAnchor.Ok());
    BodyId previous = chainAnchor.id;
    for (int i = 0; i < 2; ++i) {
        const BodyResult link = world.AddBody(
            DynamicDef(BoxShape(0.2F, 0.2F), Vec2{2.0F, 5.0F - 0.7F * static_cast<Real>(i + 1)}));
        REQUIRE(link.Ok());
        DistanceJointDef distance{};
        distance.bodyA = previous;
        distance.bodyB = link.id;
        distance.length = 0.7F;
        REQUIRE(world.AddDistanceJoint(distance).Ok());
        previous = link.id;
    }

    const BodyResult sliderBase =
        world.AddBody(StaticDef(BoxShape(0.25F, 0.25F), Vec2{5.0F, 2.0F}));
    REQUIRE(sliderBase.Ok());
    const BodyResult slider = world.AddBody(DynamicDef(BoxShape(0.4F, 0.25F), Vec2{5.0F, 2.0F}));
    REQUIRE(slider.Ok());
    PrismaticJointDef prismatic{};
    prismatic.bodyA = sliderBase.id;
    prismatic.bodyB = slider.id;
    prismatic.enableLimit = true;
    prismatic.lowerTranslation = -1.0F;
    prismatic.upperTranslation = 1.0F;
    prismatic.enableMotor = true;
    prismatic.motorSpeed = 0.8F;
    prismatic.maxMotorForce = 10.0F;
    REQUIRE(world.AddPrismaticJoint(prismatic).Ok());

    const BodyResult weldA = world.AddBody(DynamicDef(BoxShape(0.3F, 0.3F), Vec2{-5.5F, 4.0F}));
    const BodyResult weldB = world.AddBody(DynamicDef(BoxShape(0.3F, 0.3F), Vec2{-4.8F, 4.2F}));
    REQUIRE(weldA.Ok());
    REQUIRE(weldB.Ok());
    WeldJointDef weld{};
    weld.bodyA = weldA.id;
    weld.bodyB = weldB.id;
    REQUIRE(world.AddWeldJoint(weld).Ok());

    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 2; ++column) {
            const Vec2 position{-0.5F + static_cast<Real>(column) * 1.0F,
                                0.5F + static_cast<Real>(row) * 0.95F};
            REQUIRE(world.AddBody(DynamicDef(BoxShape(0.45F, 0.45F), position)).Ok());
        }
    }
}

TEST_CASE("Snapshot round-trips full state and continues deterministically", "[world][snapshot]") {
    World original;
    BuildJointScene(original);
    const BodyResult sensor = original.AddBody(StaticDef(BoxShape(0.8F, 0.2F), Vec2{0.0F, 2.5F}));
    REQUIRE(sensor.Ok());
    REQUIRE(original.SetSensor(sensor.id, true));

    for (int step = 0; step < 75; ++step) {
        REQUIRE(original.Step(kDt));
    }
    const std::vector<std::uint8_t> snapshot = original.SaveSnapshot();
    REQUIRE(!snapshot.empty());
    REQUIRE(original.JointCount() >= 5U);

    World restored;
    const BodyResult rogue = restored.AddBody(DynamicDef(BoxShape(1.0F, 1.0F), Vec2{20.0F, 20.0F}));
    REQUIRE(rogue.Ok());
    const SnapshotLoadResult loaded = restored.LoadSnapshot(snapshot);
    REQUIRE(loaded.Ok());
    REQUIRE(restored.BodyCount() == original.BodyCount());
    REQUIRE(restored.JointCount() == original.JointCount());
    REQUIRE(restored.SaveSnapshot() == snapshot);

    for (int step = 0; step < 120; ++step) {
        REQUIRE(original.Step(kDt));
        REQUIRE(restored.Step(kDt));
    }
    REQUIRE(WorldStateHash(restored) == WorldStateHash(original));
}

TEST_CASE("Snapshot preserves body and joint handle slot reuse", "[world][snapshot]") {
    World original;
    const BodyResult a = original.AddBody(DynamicDef(BoxShape(0.4F, 0.4F), Vec2{-1.0F, 2.0F}));
    const BodyResult b = original.AddBody(DynamicDef(BoxShape(0.4F, 0.4F), Vec2{0.0F, 2.0F}));
    const BodyResult c = original.AddBody(DynamicDef(BoxShape(0.4F, 0.4F), Vec2{1.0F, 2.0F}));
    REQUIRE(a.Ok());
    REQUIRE(b.Ok());
    REQUIRE(c.Ok());
    DistanceJointDef joint{};
    joint.bodyA = a.id;
    joint.bodyB = c.id;
    joint.length = 2.0F;
    REQUIRE(original.AddDistanceJoint(joint).Ok());
    REQUIRE(original.RemoveBody(b.id));

    const std::vector<std::uint8_t> snapshot = original.SaveSnapshot();
    World restored;
    REQUIRE(restored.LoadSnapshot(snapshot).Ok());
    REQUIRE(!restored.ContainsBody(b.id));
    REQUIRE(restored.ContainsBody(a.id));
    REQUIRE(restored.ContainsBody(c.id));
    REQUIRE(restored.JointCount() == 1U);

    const BodyResult addedOriginal =
        original.AddBody(DynamicDef(BoxShape(0.4F, 0.4F), Vec2{0.0F, 3.0F}));
    const BodyResult addedRestored =
        restored.AddBody(DynamicDef(BoxShape(0.4F, 0.4F), Vec2{0.0F, 3.0F}));
    REQUIRE(addedOriginal.Ok());
    REQUIRE(addedRestored.Ok());
    REQUIRE(addedOriginal.id == addedRestored.id);
    REQUIRE(addedOriginal.id != b.id);
    REQUIRE(original.SaveSnapshot() == restored.SaveSnapshot());
}

TEST_CASE("LoadSnapshot rejects malformed data without mutating the world", "[world][snapshot]") {
    World source;
    REQUIRE(source.SetGravity(Vec2{0.0F, -9.81F}));
    const BodyResult box = source.AddBody(DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.5F, 3.0F}));
    REQUIRE(box.Ok());
    for (int step = 0; step < 5; ++step) {
        REQUIRE(source.Step(kDt));
    }
    const std::vector<std::uint8_t> snapshot = source.SaveSnapshot();

    World world;
    const BodyResult existing = world.AddBody(StaticDef(BoxShape(2.0F, 0.5F), Vec2{0.0F, 0.0F}));
    REQUIRE(existing.Ok());
    const std::vector<std::uint8_t> worldBefore = world.SaveSnapshot();
    struct WriteU32At {
        static void Apply(std::vector<std::uint8_t>& bytes, std::size_t offset,
                          std::uint32_t value) {
            bytes[offset] = static_cast<std::uint8_t>(value & 0xFFU);
            bytes[offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
            bytes[offset + 2U] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
            bytes[offset + 3U] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
        }
    };

    REQUIRE(world.LoadSnapshot(std::span<const std::uint8_t>{}).error ==
            SnapshotError::TruncatedData);
    const std::uint8_t wrongMagic[8] = {'N', 'O', 'T', 'V', 'E', 'C', 'T', 'R'};
    REQUIRE(world.LoadSnapshot(wrongMagic).error == SnapshotError::InvalidFormat);

    std::vector<std::uint8_t> unsupported = snapshot;
    WriteU32At::Apply(unsupported, 8U, kSnapshotFormatVersion + 1U);
    REQUIRE(world.LoadSnapshot(unsupported).error == SnapshotError::UnsupportedVersion);

    std::vector<std::uint8_t> badFlags = snapshot;
    WriteU32At::Apply(badFlags, 12U, 1U);
    REQUIRE(world.LoadSnapshot(badFlags).error == SnapshotError::InvalidFormat);

    const std::vector<std::uint8_t> truncated(
        snapshot.begin(), snapshot.begin() + static_cast<std::ptrdiff_t>(snapshot.size() / 2U));
    REQUIRE(world.LoadSnapshot(truncated).error == SnapshotError::TruncatedData);

    std::vector<std::uint8_t> corrupted = snapshot;
    corrupted[corrupted.size() - 12U] ^= 0x5AU;
    REQUIRE(world.LoadSnapshot(corrupted).error == SnapshotError::InvalidData);

    REQUIRE(world.SaveSnapshot() == worldBefore);
    REQUIRE(world.BodyCount() == 1U);
    REQUIRE(world.ContainsBody(existing.id));
    REQUIRE(world.Step(kDt));
    REQUIRE(std::isfinite(world.Bodies()[0].transform.Translation().y));
}

} // namespace
