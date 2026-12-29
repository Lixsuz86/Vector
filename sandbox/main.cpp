#include "renderer.hpp"

// clang-format off
// GLAD must be included before GLFW so GLFW does not pull in system GL headers.
#include <glad/gl.h>
#include <GLFW/glfw3.h>
// clang-format on

#include "vectors/collision/broadphase.hpp"
#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/world/debug_draw.hpp"
#include "vectors/world/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string_view>

namespace {

using vectors::AABB2;
using vectors::Body;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::Broadphase;
using vectors::ComputeWorldAabb;
using vectors::ContactView;
using vectors::DebugColor;
using vectors::DebugDraw;
using vectors::DebugDrawOptions;
using vectors::DistanceJointDef;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::Material;
using vectors::MotionQuality;
using vectors::PairKey;
using vectors::PrismaticJointDef;
using vectors::Real;
using vectors::RevoluteJointDef;
using vectors::Rot2;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::WorldStats;
using vectors::sandbox::Color;
using vectors::sandbox::Renderer;

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;
constexpr int kSmokeWidth = 640;
constexpr int kSmokeHeight = 360;
constexpr double kFixedTimeStep = 1.0 / 60.0;
constexpr double kMaxFrameTime = 0.25;
constexpr int kMaxSubSteps = 8;
constexpr float kCircleRadius = 0.4F;
constexpr float kBoxHalfExtent = 0.5F;

enum class SceneKind {
    Stack,
    Ramp,
    Restitution,
    Pendulum,
    Chain,
    Slider,
    Bullets,
    Gallery,
};

const char* SceneName(SceneKind kind) {
    switch (kind) {
    case SceneKind::Stack:
        return "phase03_stack";
    case SceneKind::Ramp:
        return "phase03_ramp";
    case SceneKind::Restitution:
        return "phase03_restitution";
    case SceneKind::Pendulum:
        return "phase04_pendulum";
    case SceneKind::Chain:
        return "phase04_chain";
    case SceneKind::Slider:
        return "phase04_slider";
    case SceneKind::Bullets:
        return "phase05_bullets";
    case SceneKind::Gallery:
        return "phase06_2d_gallery";
    }
    return "phase03_stack";
}

bool ParseSceneName(std::string_view name, SceneKind& outKind) {
    if (name == "phase03_stack" || name == "stack") {
        outKind = SceneKind::Stack;
        return true;
    }
    if (name == "phase03_ramp" || name == "ramp") {
        outKind = SceneKind::Ramp;
        return true;
    }
    if (name == "phase03_restitution" || name == "restitution") {
        outKind = SceneKind::Restitution;
        return true;
    }
    if (name == "phase04_pendulum" || name == "pendulum") {
        outKind = SceneKind::Pendulum;
        return true;
    }
    if (name == "phase04_chain" || name == "chain") {
        outKind = SceneKind::Chain;
        return true;
    }
    if (name == "phase04_slider" || name == "slider") {
        outKind = SceneKind::Slider;
        return true;
    }
    if (name == "phase05_bullets" || name == "bullets") {
        outKind = SceneKind::Bullets;
        return true;
    }
    if (name == "phase06_2d_gallery" || name == "gallery") {
        outKind = SceneKind::Gallery;
        return true;
    }
    return false;
}

Vec2 CameraCenter(SceneKind kind) {
    switch (kind) {
    case SceneKind::Stack:
        return Vec2{0.0F, 5.2F};
    case SceneKind::Ramp:
        return Vec2{0.0F, -0.2F};
    case SceneKind::Restitution:
        return Vec2{0.0F, 4.6F};
    case SceneKind::Pendulum:
        return Vec2{0.0F, 4.4F};
    case SceneKind::Chain:
        return Vec2{0.0F, 4.0F};
    case SceneKind::Slider:
        return Vec2{0.0F, 3.0F};
    case SceneKind::Bullets:
        return Vec2{0.5F, 2.3F};
    case SceneKind::Gallery:
        return Vec2{0.3F, 4.4F};
    }
    return Vec2{0.0F, 5.0F};
}

float CameraHalfHeight(SceneKind kind) {
    switch (kind) {
    case SceneKind::Stack:
        return 6.5F;
    case SceneKind::Ramp:
        return 4.5F;
    case SceneKind::Restitution:
        return 5.2F;
    case SceneKind::Pendulum:
        return 4.0F;
    case SceneKind::Chain:
        return 5.0F;
    case SceneKind::Slider:
        return 2.6F;
    case SceneKind::Bullets:
        return 3.6F;
    case SceneKind::Gallery:
        return 7.6F;
    }
    return 6.0F;
}

bool AddStaticBox(World& world, const Vec2& position, Real halfWidth, Real halfHeight, Real angle,
                  const Material& material, BodyId* outId = nullptr) {
    const auto shape = MakeBox(halfWidth, halfHeight);
    if (!shape.Ok()) {
        return false;
    }
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape.shape;
    def.transform = Transform2{Rot2::FromAngle(angle), position};
    def.density = 1.0F;
    def.material = material;
    const vectors::BodyResult result = world.AddBody(def);
    if (outId != nullptr) {
        *outId = result.id;
    }
    return result.Ok();
}

bool AddDynamicBox(World& world, const Vec2& position, Real halfWidth, Real halfHeight, Real angle,
                   const Material& material, Real density = 1.0F, BodyId* outId = nullptr) {
    const auto shape = MakeBox(halfWidth, halfHeight);
    if (!shape.Ok()) {
        return false;
    }
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = shape.shape;
    def.transform = Transform2{Rot2::FromAngle(angle), position};
    def.density = density;
    def.material = material;
    const vectors::BodyResult result = world.AddBody(def);
    if (outId != nullptr) {
        *outId = result.id;
    }
    return result.Ok();
}

bool AddDynamicCircle(World& world, const Vec2& position, Real radius, const Material& material,
                      Real density = 1.0F, BodyId* outId = nullptr) {
    const auto shape = MakeCircle(radius);
    if (!shape.Ok()) {
        return false;
    }
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = shape.shape;
    def.transform = Transform2{Rot2{}, position};
    def.density = density;
    def.material = material;
    const vectors::BodyResult result = world.AddBody(def);
    if (outId != nullptr) {
        *outId = result.id;
    }
    return result.Ok();
}

bool BuildStackScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material groundMaterial{};
    groundMaterial.friction = 0.6F;
    groundMaterial.restitution = 0.0F;
    if (!AddStaticBox(world, Vec2{0.0F, 0.0F}, 8.0F, 0.5F, 0.0F, groundMaterial)) {
        return false;
    }
    if (!AddStaticBox(world, Vec2{-8.5F, 3.0F}, 0.5F, 3.5F, 0.0F, groundMaterial)) {
        return false;
    }
    if (!AddStaticBox(world, Vec2{8.5F, 3.0F}, 0.5F, 3.5F, 0.0F, groundMaterial)) {
        return false;
    }

    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.0F;
    for (int i = 0; i < 10; ++i) {
        const Vec2 position{0.0F, 1.0F + static_cast<Real>(i)};
        if (!AddDynamicBox(world, position, kBoxHalfExtent, kBoxHalfExtent, 0.0F, boxMaterial)) {
            return false;
        }
    }
    return true;
}

bool BuildRampScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    if (!AddStaticBox(world, Vec2{0.0F, -2.5F}, 10.0F, 0.5F, 0.0F, floorMaterial)) {
        return false;
    }
    if (!AddStaticBox(world, Vec2{-8.5F, 0.0F}, 0.5F, 2.5F, 0.0F, floorMaterial)) {
        return false;
    }

    const Real rampAngle = 0.28F;
    Material rampMaterial{};
    rampMaterial.friction = 0.35F;
    rampMaterial.restitution = 0.15F;
    const Transform2 rampTransform{Rot2::FromAngle(rampAngle), Vec2{0.0F, 0.2F}};
    if (!AddStaticBox(world, rampTransform.Translation(), 5.0F, 0.25F, rampAngle, rampMaterial)) {
        return false;
    }

    Material objectMaterial{};
    objectMaterial.friction = 0.35F;
    objectMaterial.restitution = 0.15F;
    const Real boxHalf = 0.35F;
    const Real circleRadius = 0.3F;
    const Real surfaceLocalY = 0.25F;
    const Real boxLocalY = surfaceLocalY + boxHalf + 0.02F;
    const Real circleLocalY = surfaceLocalY + circleRadius + 0.02F;
    for (int i = 0; i < 8; ++i) {
        const Real localX = -3.5F + static_cast<Real>(i);
        if ((i % 2) == 0) {
            const Vec2 position = rampTransform.TransformPoint(Vec2{localX, boxLocalY});
            if (!AddDynamicBox(world, position, boxHalf, boxHalf, rampAngle, objectMaterial)) {
                return false;
            }
        } else {
            const Vec2 position = rampTransform.TransformPoint(Vec2{localX, circleLocalY});
            if (!AddDynamicCircle(world, position, circleRadius, objectMaterial)) {
                return false;
            }
        }
    }
    return true;
}

bool BuildRestitutionScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material floorMaterial{};
    floorMaterial.friction = 0.4F;
    floorMaterial.restitution = 0.0F;
    if (!AddStaticBox(world, Vec2{0.0F, 0.0F}, 9.0F, 0.5F, 0.0F, floorMaterial)) {
        return false;
    }

    const float restitutionValues[] = {0.0F, 0.25F, 0.5F, 0.75F, 0.95F};
    for (int i = 0; i < 5; ++i) {
        Material material{};
        material.friction = 0.2F;
        material.restitution = restitutionValues[i];
        const Vec2 position{-4.0F + static_cast<Real>(i) * 2.0F, 6.0F};
        if (!AddDynamicCircle(world, position, kCircleRadius, material)) {
            return false;
        }
    }
    return true;
}

bool BuildPendulumScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material anchorMaterial{};
    anchorMaterial.friction = 0.6F;
    anchorMaterial.restitution = 0.0F;
    BodyId anchorId{};
    if (!AddStaticBox(world, Vec2{0.0F, 5.5F}, 0.25F, 0.25F, 0.0F, anchorMaterial, &anchorId)) {
        return false;
    }
    Material bobMaterial{};
    bobMaterial.friction = 0.5F;
    bobMaterial.restitution = 0.1F;
    const Real rodLength = 1.8F;
    const Vec2 bobPosition{rodLength, 5.5F};
    BodyId bobId{};
    if (!AddDynamicCircle(world, bobPosition, 0.35F, bobMaterial, 2.0F, &bobId)) {
        return false;
    }
    RevoluteJointDef jointDef{};
    jointDef.bodyA = anchorId;
    jointDef.bodyB = bobId;
    jointDef.localAnchorA = Vec2{0.0F, 0.0F};
    jointDef.localAnchorB = Vec2{-rodLength, 0.0F};
    return world.AddRevoluteJoint(jointDef).Ok();
}

bool BuildChainScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material anchorMaterial{};
    anchorMaterial.friction = 0.6F;
    anchorMaterial.restitution = 0.0F;
    BodyId previous{};
    if (!AddStaticBox(world, Vec2{0.0F, 6.8F}, 0.25F, 0.25F, 0.0F, anchorMaterial, &previous)) {
        return false;
    }
    Material linkMaterial{};
    linkMaterial.friction = 0.4F;
    linkMaterial.restitution = 0.1F;
    constexpr int kLinkCount = 6;
    constexpr Real kLinkLength = 0.75F;
    for (int i = 1; i <= kLinkCount; ++i) {
        const Vec2 position{0.0F, 6.8F - kLinkLength * static_cast<Real>(i)};
        BodyId linkId{};
        if (!AddDynamicBox(world, position, 0.22F, 0.22F, 0.0F, linkMaterial, 1.0F, &linkId)) {
            return false;
        }
        DistanceJointDef jointDef{};
        jointDef.bodyA = previous;
        jointDef.bodyB = linkId;
        jointDef.length = kLinkLength;
        if (!world.AddDistanceJoint(jointDef).Ok()) {
            return false;
        }
        if (i == kLinkCount) {
            if (!world.SetLinearVelocity(linkId, Vec2{2.5F, 0.0F})) {
                return false;
            }
        }
        previous = linkId;
    }
    return true;
}

bool BuildSliderScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material railMaterial{};
    railMaterial.friction = 0.6F;
    railMaterial.restitution = 0.0F;
    BodyId baseId{};
    if (!AddStaticBox(world, Vec2{0.0F, 3.0F}, 0.3F, 0.3F, 0.0F, railMaterial, &baseId)) {
        return false;
    }
    Material sliderMaterial{};
    sliderMaterial.friction = 0.4F;
    sliderMaterial.restitution = 0.0F;
    BodyId sliderId{};
    if (!AddDynamicBox(world, Vec2{0.0F, 3.0F}, 0.5F, 0.3F, 0.0F, sliderMaterial, 1.5F,
                       &sliderId)) {
        return false;
    }
    PrismaticJointDef jointDef{};
    jointDef.bodyA = baseId;
    jointDef.bodyB = sliderId;
    jointDef.localAxisA = Vec2{1.0F, 0.0F};
    jointDef.enableLimit = true;
    jointDef.lowerTranslation = -2.0F;
    jointDef.upperTranslation = 2.0F;
    jointDef.enableMotor = true;
    jointDef.motorSpeed = 1.6F;
    jointDef.maxMotorForce = 60.0F;
    return world.AddPrismaticJoint(jointDef).Ok();
}

bool AddBullet(World& world, const Vec2& position, Real radius, const Vec2& velocity,
               MotionQuality quality, const Material& material) {
    const auto shape = MakeCircle(radius);
    if (!shape.Ok()) {
        return false;
    }
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = shape.shape;
    def.transform = Transform2{Rot2{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    def.motionQuality = quality;
    return world.AddBody(def).Ok();
}

bool BuildBulletsScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    Material frameMaterial{};
    frameMaterial.friction = 0.3F;
    frameMaterial.restitution = 0.0F;
    if (!AddStaticBox(world, Vec2{0.0F, 2.3F}, 0.02F, 2.2F, 0.0F, frameMaterial)) {
        return false;
    }
    if (!AddStaticBox(world, Vec2{4.4F, 2.3F}, 1.0F, 2.2F, 0.0F, frameMaterial)) {
        return false;
    }
    if (!AddStaticBox(world, Vec2{0.5F, 0.0F}, 4.5F, 0.15F, 0.0F, frameMaterial)) {
        return false;
    }

    Material bulletMaterial{};
    bulletMaterial.friction = 0.2F;
    bulletMaterial.restitution = 0.0F;
    constexpr int kLaneCount = 3;
    for (int lane = 0; lane < kLaneCount; ++lane) {
        const Real y = 0.8F + static_cast<Real>(lane) * 1.5F;
        const Real radius = 0.16F + static_cast<Real>(lane) * 0.02F;
        const Vec2 velocity{60.0F, 0.0F};
        // Continuous bullet starts behind its discrete twin; the discrete one
        // tunnels through the divider and stops on the right catcher.
        if (!AddBullet(world, Vec2{-4.4F, y}, radius, velocity, MotionQuality::Continuous,
                       bulletMaterial)) {
            return false;
        }
        if (!AddBullet(world, Vec2{-3.8F, y}, radius, velocity, MotionQuality::Discrete,
                       bulletMaterial)) {
            return false;
        }
    }
    return true;
}

bool BuildGalleryScene(World& world) {
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material groundMaterial{};
    groundMaterial.friction = 0.6F;
    groundMaterial.restitution = 0.0F;
    if (!AddStaticBox(world, Vec2{0.3F, -0.5F}, 13.5F, 0.5F, 0.0F, groundMaterial)) {
        return false;
    }
    if (!AddStaticBox(world, Vec2{-13.2F, 4.0F}, 0.4F, 4.5F, 0.0F, groundMaterial)) {
        return false;
    }
    if (!AddStaticBox(world, Vec2{13.8F, 4.0F}, 0.4F, 4.5F, 0.0F, groundMaterial)) {
        return false;
    }

    // Stack cluster on the left.
    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.0F;
    for (int i = 0; i < 4; ++i) {
        const Vec2 position{-11.0F, 0.5F + static_cast<Real>(i) * 0.96F};
        if (!AddDynamicBox(world, position, 0.45F, 0.45F, 0.0F, boxMaterial)) {
            return false;
        }
    }

    // Ramp with mixed shapes.
    const Real rampAngle = 0.24F;
    Material rampMaterial{};
    rampMaterial.friction = 0.35F;
    rampMaterial.restitution = 0.15F;
    const Transform2 rampTransform{Rot2::FromAngle(rampAngle), Vec2{-7.6F, 1.8F}};
    if (!AddStaticBox(world, rampTransform.Translation(), 2.2F, 0.22F, rampAngle, rampMaterial)) {
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        const Real localX = -1.1F + static_cast<Real>(i) * 0.75F;
        if ((i % 2) == 0) {
            const Vec2 position = rampTransform.TransformPoint(Vec2{localX, 0.22F + 0.28F + 0.02F});
            if (!AddDynamicBox(world, position, 0.28F, 0.28F, rampAngle, rampMaterial)) {
                return false;
            }
        } else {
            const Vec2 position = rampTransform.TransformPoint(Vec2{localX, 0.22F + 0.24F + 0.02F});
            if (!AddDynamicCircle(world, position, 0.24F, rampMaterial)) {
                return false;
            }
        }
    }

    // Restitution row.
    const float restitutionValues[3] = {0.0F, 0.45F, 0.9F};
    for (int i = 0; i < 3; ++i) {
        Material material{};
        material.friction = 0.25F;
        material.restitution = restitutionValues[i];
        const Vec2 position{-2.6F + static_cast<Real>(i) * 1.25F, 5.6F};
        if (!AddDynamicCircle(world, position, 0.3F, material)) {
            return false;
        }
    }

    // Pendulum.
    Material anchorMaterial{};
    anchorMaterial.friction = 0.6F;
    anchorMaterial.restitution = 0.0F;
    BodyId pendulumAnchor{};
    if (!AddStaticBox(world, Vec2{2.6F, 6.0F}, 0.2F, 0.2F, 0.0F, anchorMaterial, &pendulumAnchor)) {
        return false;
    }
    Material bobMaterial{};
    bobMaterial.friction = 0.5F;
    bobMaterial.restitution = 0.1F;
    const Real rodLength = 1.4F;
    BodyId bobId{};
    if (!AddDynamicCircle(world, Vec2{2.6F + rodLength, 6.0F}, 0.32F, bobMaterial, 2.0F, &bobId)) {
        return false;
    }
    RevoluteJointDef pendulumJoint{};
    pendulumJoint.bodyA = pendulumAnchor;
    pendulumJoint.bodyB = bobId;
    pendulumJoint.localAnchorB = Vec2{-rodLength, 0.0F};
    if (!world.AddRevoluteJoint(pendulumJoint).Ok()) {
        return false;
    }

    // Chain.
    BodyId previous{};
    if (!AddStaticBox(world, Vec2{6.2F, 6.6F}, 0.2F, 0.2F, 0.0F, anchorMaterial, &previous)) {
        return false;
    }
    Material linkMaterial{};
    linkMaterial.friction = 0.4F;
    linkMaterial.restitution = 0.1F;
    constexpr int kGalleryLinks = 4;
    constexpr Real kGalleryLinkLength = 0.7F;
    for (int i = 1; i <= kGalleryLinks; ++i) {
        const Vec2 position{6.2F, 6.6F - kGalleryLinkLength * static_cast<Real>(i)};
        BodyId linkId{};
        if (!AddDynamicBox(world, position, 0.2F, 0.2F, 0.0F, linkMaterial, 1.0F, &linkId)) {
            return false;
        }
        DistanceJointDef jointDef{};
        jointDef.bodyA = previous;
        jointDef.bodyB = linkId;
        jointDef.length = kGalleryLinkLength;
        if (!world.AddDistanceJoint(jointDef).Ok()) {
            return false;
        }
        if (i == kGalleryLinks) {
            if (!world.SetLinearVelocity(linkId, Vec2{1.8F, 0.0F})) {
                return false;
            }
        }
        previous = linkId;
    }

    // Motor-driven slider.
    BodyId sliderBase{};
    if (!AddStaticBox(world, Vec2{9.4F, 3.4F}, 0.25F, 0.25F, 0.0F, anchorMaterial, &sliderBase)) {
        return false;
    }
    Material sliderMaterial{};
    sliderMaterial.friction = 0.4F;
    sliderMaterial.restitution = 0.0F;
    BodyId sliderId{};
    if (!AddDynamicBox(world, Vec2{9.4F, 3.4F}, 0.45F, 0.28F, 0.0F, sliderMaterial, 1.5F,
                       &sliderId)) {
        return false;
    }
    PrismaticJointDef sliderJoint{};
    sliderJoint.bodyA = sliderBase;
    sliderJoint.bodyB = sliderId;
    sliderJoint.localAxisA = Vec2{1.0F, 0.0F};
    sliderJoint.enableLimit = true;
    sliderJoint.lowerTranslation = -1.4F;
    sliderJoint.upperTranslation = 1.4F;
    sliderJoint.enableMotor = true;
    sliderJoint.motorSpeed = 1.4F;
    sliderJoint.maxMotorForce = 50.0F;
    if (!world.AddPrismaticJoint(sliderJoint).Ok()) {
        return false;
    }

    // Sensor pad with a falling box triggering overlap events.
    const auto sensorShape = MakeBox(1.1F, 0.18F);
    if (!sensorShape.Ok()) {
        return false;
    }
    BodyDef sensorDef{};
    sensorDef.type = BodyType::Static;
    sensorDef.shape = sensorShape.shape;
    sensorDef.transform = Transform2{Rot2{}, Vec2{11.4F, 1.2F}};
    sensorDef.density = 1.0F;
    sensorDef.material = anchorMaterial;
    sensorDef.isSensor = true;
    if (!world.AddBody(sensorDef).Ok()) {
        return false;
    }
    if (!AddDynamicBox(world, Vec2{11.4F, 4.6F}, 0.35F, 0.35F, 0.2F, boxMaterial)) {
        return false;
    }

    // CCD lane at the top right: a continuous bullet stops on the divider.
    if (!AddStaticBox(world, Vec2{11.3F, 7.4F}, 0.03F, 1.2F, 0.0F, anchorMaterial)) {
        return false;
    }
    Material bulletMaterial{};
    bulletMaterial.friction = 0.2F;
    bulletMaterial.restitution = 0.0F;
    if (!AddBullet(world, Vec2{9.9F, 7.4F}, 0.16F, Vec2{40.0F, 0.0F}, MotionQuality::Continuous,
                   bulletMaterial)) {
        return false;
    }
    return true;
}

bool BuildScene(World& world, SceneKind kind) {
    switch (kind) {
    case SceneKind::Stack:
        return BuildStackScene(world);
    case SceneKind::Ramp:
        return BuildRampScene(world);
    case SceneKind::Restitution:
        return BuildRestitutionScene(world);
    case SceneKind::Pendulum:
        return BuildPendulumScene(world);
    case SceneKind::Chain:
        return BuildChainScene(world);
    case SceneKind::Slider:
        return BuildSliderScene(world);
    case SceneKind::Bullets:
        return BuildBulletsScene(world);
    case SceneKind::Gallery:
        return BuildGalleryScene(world);
    }
    return false;
}

Color WithAlpha(Color color, float alpha) {
    color.alpha = alpha;
    return color;
}

Color BodyColor(const Body& body) {
    if (body.type == BodyType::Static) {
        return Color{0.42F, 0.48F, 0.57F, 1.0F};
    }
    if (body.type == BodyType::Kinematic) {
        return Color{0.68F, 0.45F, 0.92F, 1.0F};
    }
    const float restitution = std::clamp(body.material.restitution, 0.0F, 1.0F);
    return Color{0.40F + 0.55F * restitution, 0.80F - 0.40F * restitution,
                 0.95F - 0.70F * restitution, 1.0F};
}

Color BodyOutlineColor(const Body& body) {
    if (body.type == BodyType::Dynamic && body.motionQuality == MotionQuality::Continuous) {
        return Color{0.35F, 1.0F, 0.55F, 1.0F};
    }
    return BodyColor(body);
}

bool IsFiniteBody(const Body& body) {
    return std::isfinite(body.transform.Translation().x) &&
           std::isfinite(body.transform.Translation().y) &&
           std::isfinite(body.transform.Rotation().Cos()) &&
           std::isfinite(body.transform.Rotation().Sin()) && std::isfinite(body.linearVelocity.x) &&
           std::isfinite(body.linearVelocity.y) && std::isfinite(body.angularVelocity);
}

Color FromDebugColor(DebugColor color) {
    return Color{static_cast<float>((color >> 24U) & 0xFFU) / 255.0F,
                 static_cast<float>((color >> 16U) & 0xFFU) / 255.0F,
                 static_cast<float>((color >> 8U) & 0xFFU) / 255.0F,
                 static_cast<float>(color & 0xFFU) / 255.0F};
}

struct DebugDrawTarget {
    Renderer* renderer = nullptr;
};

void DrawDebugLine(void* userData, const Vec2& from, const Vec2& to, DebugColor color) {
    static_cast<DebugDrawTarget*>(userData)->renderer->DrawLine(from, to, FromDebugColor(color));
}

void DrawDebugPoint(void* userData, const Vec2& position, Real size, DebugColor color) {
    static_cast<DebugDrawTarget*>(userData)->renderer->DrawCross(position, size,
                                                                 FromDebugColor(color));
}

void DrawDebugOverlay(Renderer& renderer, const World& world, bool showAabbs, bool showPairs,
                      bool showContacts) {
    DebugDrawTarget target{&renderer};
    DebugDraw draw{};
    draw.userData = &target;
    draw.line = &DrawDebugLine;
    draw.point = &DrawDebugPoint;
    DebugDrawOptions options{};
    options.shapes = false;
    options.aabbs = showAabbs;
    options.contacts = showContacts;
    options.contactNormals = showContacts;
    options.joints = true;
    options.sleepState = true;
    world.DrawDebug(draw, options);

    if (showPairs) {
        const auto bodies = world.Bodies();
        Broadphase broadphase;
        broadphase.Reserve(bodies.size());
        for (std::size_t i = 0U; i < bodies.size(); ++i) {
            if (!bodies[i].active) {
                continue;
            }
            (void)broadphase.AddProxy(static_cast<std::uint32_t>(i),
                                      ComputeWorldAabb(bodies[i].shape, bodies[i].transform));
        }
        std::vector<PairKey> pairs;
        broadphase.ComputePairs(pairs);
        const Color pairColor{0.35F, 0.82F, 0.88F, 0.22F};
        for (const PairKey& pair : pairs) {
            if (pair.first >= bodies.size() || pair.second >= bodies.size()) {
                continue;
            }
            const Body& bodyA = bodies[pair.first];
            const Body& bodyB = bodies[pair.second];
            if (!bodyA.active || !bodyB.active) {
                continue;
            }
            renderer.DrawLine(bodyA.transform.Translation(), bodyB.transform.Translation(),
                              pairColor);
        }
    }

    if (showContacts) {
        for (const ContactView& contact : world.Contacts()) {
            const Color pointColor{1.0F, 0.95F, 0.35F, 1.0F};
            const Color normalColor{1.0F, 0.38F, 0.25F, 1.0F};
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                const auto& point = contact.manifold.points[i];
                renderer.DrawCross(point.position, 0.08F, pointColor);
                renderer.DrawArrow(point.position, contact.manifold.normal, 0.55F, normalColor);
            }
        }
    }
}

void DrawWorld(Renderer& renderer, const World& world, SceneKind kind, bool showAabbs,
               bool showPairs, bool showContacts) {
    renderer.Begin(CameraCenter(kind), CameraHalfHeight(kind), 1.0F);
    for (const Body& body : world.Bodies()) {
        if (!body.active) {
            continue;
        }
        const Color color = BodyColor(body);
        renderer.DrawFilledShape(body.shape, body.transform, WithAlpha(color, 0.22F));
        renderer.DrawShapeOutline(body.shape, body.transform, BodyOutlineColor(body));
    }
    DrawDebugOverlay(renderer, world, showAabbs, showPairs, showContacts);
}

bool RunSmokeTest() {
    if (glfwInit() == GLFW_FALSE) {
        std::fprintf(stderr, "smoke: GLFW initialization failed\n");
        return false;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWwindow* window =
        glfwCreateWindow(kSmokeWidth, kSmokeHeight, "Vectors Sandbox 2D Smoke", nullptr, nullptr);
    if (window == nullptr) {
        std::fprintf(stderr, "smoke: failed to create OpenGL 3.3 window\n");
        glfwTerminate();
        return false;
    }
    glfwMakeContextCurrent(window);
    const int glVersion = gladLoadGL(glfwGetProcAddress);
    if (glVersion == 0) {
        std::fprintf(stderr, "smoke: failed to load OpenGL functions\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return false;
    }

    Renderer renderer;
    if (!renderer.Initialize()) {
        std::fprintf(stderr, "smoke: renderer initialization failed\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return false;
    }

    bool success = true;
    const SceneKind scenes[] = {SceneKind::Stack,    SceneKind::Ramp,   SceneKind::Restitution,
                                SceneKind::Pendulum, SceneKind::Chain,  SceneKind::Slider,
                                SceneKind::Bullets,  SceneKind::Gallery};
    for (const SceneKind kind : scenes) {
        World world;
        if (!BuildScene(world, kind)) {
            std::fprintf(stderr, "smoke: failed to build scene %s\n", SceneName(kind));
            success = false;
            break;
        }
        constexpr int kSmokeSteps = 120;
        for (int step = 0; step < kSmokeSteps; ++step) {
            if (!world.Step(static_cast<Real>(kFixedTimeStep))) {
                std::fprintf(stderr, "smoke: step failed in %s\n", SceneName(kind));
                success = false;
                break;
            }
            for (const Body& body : world.Bodies()) {
                if (body.active && !IsFiniteBody(body)) {
                    std::fprintf(stderr, "smoke: non-finite body in %s\n", SceneName(kind));
                    success = false;
                    break;
                }
            }
            if (!success) {
                break;
            }
        }
        if (!success) {
            break;
        }

        for (int frame = 0; frame < 2; ++frame) {
            glViewport(0, 0, kSmokeWidth, kSmokeHeight);
            glClearColor(0.07F, 0.08F, 0.11F, 1.0F);
            glClear(GL_COLOR_BUFFER_BIT);
            DrawWorld(renderer, world, kind, true, true, true);
            renderer.End();
            const GLenum error = glGetError();
            if (error != GL_NO_ERROR) {
                std::fprintf(stderr, "smoke: OpenGL error 0x%04X in %s\n",
                             static_cast<unsigned int>(error), SceneName(kind));
                success = false;
                break;
            }
            glfwSwapBuffers(window);
        }
        if (!success) {
            break;
        }
        const WorldStats stats = world.Stats();
        std::printf("[smoke] %s: %u bodies, %u contacts, %u solver iterations, OpenGL %d\n",
                    SceneName(kind), stats.bodyCount, stats.contactConstraints,
                    stats.solverIterations, GLAD_VERSION_MAJOR(glVersion));
    }

    renderer.Shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return success;
}

void PrintUsage(const char* executable) {
    std::printf("Usage: %s [--scene <phase03_stack|phase03_ramp|phase03_restitution|"
                "phase04_pendulum|phase04_chain|phase04_slider|phase05_bullets|"
                "phase06_2d_gallery>] [--smoke]\n",
                executable);
    std::printf("Controls: 1-8 switch scene, R reset, Space pause, B AABBs, P pairs, C contacts, "
                "Esc quit.\n");
}

} // namespace

int main(int argc, char* argv[]) {
    SceneKind scene = SceneKind::Stack;
    bool smoke = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument(argv[i]);
        if (argument == "--smoke") {
            smoke = true;
        } else if (argument == "--scene") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--scene requires a scene name\n");
                return 2;
            }
            ++i;
            if (!ParseSceneName(argv[i], scene)) {
                std::fprintf(stderr, "unknown scene: %s\n", argv[i]);
                return 2;
            }
        } else if (argument == "--help" || argument == "-h") {
            PrintUsage(argv[0]);
            return 0;
        } else {
            std::fprintf(stderr, "unknown argument: %s\n", argv[i]);
            return 2;
        }
    }

    if (smoke) {
        return RunSmokeTest() ? 0 : 1;
    }

    if (glfwInit() == GLFW_FALSE) {
        std::fprintf(stderr, "GLFW initialization failed\n");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* window = glfwCreateWindow(kWindowWidth, kWindowHeight,
                                          "Vectors Sandbox 2D - Phase 08", nullptr, nullptr);
    if (window == nullptr) {
        std::fprintf(stderr, "Failed to create an OpenGL 3.3 core window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    const int glVersion = gladLoadGL(glfwGetProcAddress);
    if (glVersion == 0) {
        std::fprintf(stderr, "Failed to load OpenGL functions\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    Renderer renderer;
    if (!renderer.Initialize()) {
        std::fprintf(stderr, "Failed to initialize renderer\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    World world;
    if (!BuildScene(world, scene)) {
        std::fprintf(stderr, "Failed to build scene %s\n", SceneName(scene));
        renderer.Shutdown();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    bool paused = false;
    bool showAabbs = false;
    bool showPairs = false;
    bool showContacts = true;
    int previousScene1Key = -1;
    int previousScene2Key = -1;
    int previousScene3Key = -1;
    int previousScene4Key = -1;
    int previousScene5Key = -1;
    int previousScene6Key = -1;
    int previousScene7Key = -1;
    int previousScene8Key = -1;
    int previousResetKey = -1;
    int previousPauseKey = -1;
    int previousAabbKey = -1;
    int previousPairsKey = -1;
    int previousContactsKey = -1;

    std::printf("Vectors Sandbox 2D - Phase 08 (OpenGL %d.%d)\n", GLAD_VERSION_MAJOR(glVersion),
                GLAD_VERSION_MINOR(glVersion));
    std::printf("Scene: %s\n", SceneName(scene));
    PrintUsage(argv[0]);

    double previousTime = glfwGetTime();
    double accumulator = 0.0;
    double lastTitleUpdate = previousTime;
    std::uint32_t totalSteps = 0U;

    while (glfwWindowShouldClose(window) == GLFW_FALSE) {
        glfwPollEvents();

        const bool escapePressed = glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS;
        if (escapePressed) {
            glfwSetWindowShouldClose(window, GLFW_TRUE);
        }

        const auto keyPressed = [&window](int key, int& previousKey) noexcept {
            const int state = glfwGetKey(window, key);
            const bool pressed = state == GLFW_PRESS && previousKey != GLFW_PRESS;
            previousKey = state;
            return pressed;
        };

        SceneKind requestedScene = scene;
        bool sceneChanged = false;
        const bool scene1Pressed = keyPressed(GLFW_KEY_1, previousScene1Key);
        const bool scene2Pressed = keyPressed(GLFW_KEY_2, previousScene2Key);
        const bool scene3Pressed = keyPressed(GLFW_KEY_3, previousScene3Key);
        const bool scene4Pressed = keyPressed(GLFW_KEY_4, previousScene4Key);
        const bool scene5Pressed = keyPressed(GLFW_KEY_5, previousScene5Key);
        const bool scene6Pressed = keyPressed(GLFW_KEY_6, previousScene6Key);
        const bool scene7Pressed = keyPressed(GLFW_KEY_7, previousScene7Key);
        const bool scene8Pressed = keyPressed(GLFW_KEY_8, previousScene8Key);
        if (scene1Pressed) {
            requestedScene = SceneKind::Stack;
            sceneChanged = true;
        } else if (scene2Pressed) {
            requestedScene = SceneKind::Ramp;
            sceneChanged = true;
        } else if (scene3Pressed) {
            requestedScene = SceneKind::Restitution;
            sceneChanged = true;
        } else if (scene4Pressed) {
            requestedScene = SceneKind::Pendulum;
            sceneChanged = true;
        } else if (scene5Pressed) {
            requestedScene = SceneKind::Chain;
            sceneChanged = true;
        } else if (scene6Pressed) {
            requestedScene = SceneKind::Slider;
            sceneChanged = true;
        } else if (scene7Pressed) {
            requestedScene = SceneKind::Bullets;
            sceneChanged = true;
        } else if (scene8Pressed) {
            requestedScene = SceneKind::Gallery;
            sceneChanged = true;
        }
        if (sceneChanged && requestedScene != scene) {
            scene = requestedScene;
            world = World{};
            if (!BuildScene(world, scene)) {
                std::fprintf(stderr, "Failed to build scene %s\n", SceneName(scene));
                break;
            }
            accumulator = 0.0;
            totalSteps = 0U;
        }

        const int resetState = glfwGetKey(window, GLFW_KEY_R);
        if (resetState == GLFW_PRESS && previousResetKey != GLFW_PRESS) {
            world = World{};
            if (!BuildScene(world, scene)) {
                std::fprintf(stderr, "Failed to reset scene %s\n", SceneName(scene));
                break;
            }
            accumulator = 0.0;
            totalSteps = 0U;
        }
        previousResetKey = resetState;

        const int pauseState = glfwGetKey(window, GLFW_KEY_SPACE);
        if (pauseState == GLFW_PRESS && previousPauseKey != GLFW_PRESS) {
            paused = !paused;
        }
        previousPauseKey = pauseState;

        const int aabbState = glfwGetKey(window, GLFW_KEY_B);
        if (aabbState == GLFW_PRESS && previousAabbKey != GLFW_PRESS) {
            showAabbs = !showAabbs;
        }
        previousAabbKey = aabbState;

        const int pairsState = glfwGetKey(window, GLFW_KEY_P);
        if (pairsState == GLFW_PRESS && previousPairsKey != GLFW_PRESS) {
            showPairs = !showPairs;
        }
        previousPairsKey = pairsState;

        const int contactsState = glfwGetKey(window, GLFW_KEY_C);
        if (contactsState == GLFW_PRESS && previousContactsKey != GLFW_PRESS) {
            showContacts = !showContacts;
        }
        previousContactsKey = contactsState;

        const double now = glfwGetTime();
        double frameTime = now - previousTime;
        previousTime = now;
        if (frameTime > kMaxFrameTime) {
            frameTime = kMaxFrameTime;
        }
        if (!paused) {
            accumulator += frameTime;
            int subSteps = 0;
            while (accumulator >= kFixedTimeStep && subSteps < kMaxSubSteps) {
                if (!world.Step(static_cast<Real>(kFixedTimeStep))) {
                    break;
                }
                accumulator -= kFixedTimeStep;
                ++subSteps;
                ++totalSteps;
            }
        }

        int framebufferWidth = 0;
        int framebufferHeight = 0;
        glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
        if (framebufferWidth > 0 && framebufferHeight > 0) {
            glViewport(0, 0, framebufferWidth, framebufferHeight);
            glClearColor(0.07F, 0.08F, 0.11F, 1.0F);
            glClear(GL_COLOR_BUFFER_BIT);
            const float aspect =
                static_cast<float>(framebufferWidth) / static_cast<float>(framebufferHeight);
            renderer.Begin(CameraCenter(scene), CameraHalfHeight(scene), aspect);
            for (const Body& body : world.Bodies()) {
                if (!body.active) {
                    continue;
                }
                const Color color = BodyColor(body);
                renderer.DrawFilledShape(body.shape, body.transform, WithAlpha(color, 0.22F));
                renderer.DrawShapeOutline(body.shape, body.transform, BodyOutlineColor(body));
            }
            DrawDebugOverlay(renderer, world, showAabbs, showPairs, showContacts);
            renderer.End();
            glfwSwapBuffers(window);
        }

        if (now - lastTitleUpdate >= 0.5) {
            const WorldStats stats = world.Stats();
            char title[256] = {};
            std::snprintf(title, sizeof(title),
                          "Vectors Sandbox 2D - %s | bodies %u | contacts %u | steps %u%s",
                          SceneName(scene), stats.bodyCount, stats.contactConstraints, totalSteps,
                          paused ? " | PAUSED" : "");
            glfwSetWindowTitle(window, title);
            lastTitleUpdate = now;
        }
    }

    renderer.Shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
