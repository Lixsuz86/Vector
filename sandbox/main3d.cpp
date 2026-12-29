#include "renderer3d.hpp"

// clang-format off
// GLAD must be included before GLFW so GLFW does not pull in system GL headers.
#include <glad/gl.h>
#include <GLFW/glfw3.h>
// clang-format on

#include "vectors/collision/shapes3d.hpp"
#include "vectors/constraints/joints3d.hpp"
#include "vectors/dynamics/body3.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/quat.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"
#include "vectors/world/debug_draw3d.hpp"
#include "vectors/world/world3.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string_view>

namespace {

using vectors::BallSocketJoint3Def;
using vectors::Body3;
using vectors::Body3Def;
using vectors::BodyId;
using vectors::BodyType;
using vectors::DebugColor;
using vectors::DebugDraw3;
using vectors::DebugDrawOptions3;
using vectors::HingeJoint3Def;
using vectors::MakeBox3;
using vectors::MakeCapsule;
using vectors::MakeSphere;
using vectors::Material;
using vectors::Quat;
using vectors::Real;
using vectors::Transform3;
using vectors::Vec3;
using vectors::World3;
using vectors::WorldStats;
using vectors::sandbox::Color;
using vectors::sandbox::OrbitCamera3;
using vectors::sandbox::Renderer3D;

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;
constexpr int kSmokeWidth = 640;
constexpr int kSmokeHeight = 360;
constexpr double kFixedTimeStep = 1.0 / 60.0;
constexpr double kMaxFrameTime = 0.25;
constexpr int kMaxSubSteps = 8;

enum class SceneKind {
    Stack3D,
    Pyramid3D,
    Ramp3D,
    Ragdoll3D,
    HingeMotor3D,
};

const char* SceneName(SceneKind kind) {
    switch (kind) {
    case SceneKind::Stack3D:
        return "phase08_stack";
    case SceneKind::Pyramid3D:
        return "phase08_pyramid";
    case SceneKind::Ramp3D:
        return "phase08_ramp";
    case SceneKind::Ragdoll3D:
        return "phase08_ragdoll";
    case SceneKind::HingeMotor3D:
        return "phase08_hinge_motor";
    }
    return "phase08_stack";
}

bool ParseSceneName(std::string_view name, SceneKind& outKind) {
    if (name == "phase08_stack") {
        outKind = SceneKind::Stack3D;
        return true;
    }
    if (name == "phase08_pyramid") {
        outKind = SceneKind::Pyramid3D;
        return true;
    }
    if (name == "phase08_ramp") {
        outKind = SceneKind::Ramp3D;
        return true;
    }
    if (name == "phase08_ragdoll") {
        outKind = SceneKind::Ragdoll3D;
        return true;
    }
    if (name == "phase08_hinge_motor") {
        outKind = SceneKind::HingeMotor3D;
        return true;
    }
    return false;
}

bool AddBox3(World3& world, BodyType type, const Transform3& transform, const Vec3& halfExtents,
             const Material& material, Real density = 1.0F, BodyId* outId = nullptr) {
    const auto shape = MakeBox3(halfExtents);
    if (!shape.Ok()) {
        return false;
    }
    Body3Def def{};
    def.type = type;
    def.shape = shape.shape;
    def.transform = transform;
    def.density = density;
    def.material = material;
    const vectors::Body3Result result = world.AddBody(def);
    if (outId != nullptr) {
        *outId = result.id;
    }
    return result.Ok();
}

bool AddSphere3(World3& world, BodyType type, const Transform3& transform, Real radius,
                const Material& material, Real density = 1.0F, BodyId* outId = nullptr) {
    const auto shape = MakeSphere(radius);
    if (!shape.Ok()) {
        return false;
    }
    Body3Def def{};
    def.type = type;
    def.shape = shape.shape;
    def.transform = transform;
    def.density = density;
    def.material = material;
    const vectors::Body3Result result = world.AddBody(def);
    if (outId != nullptr) {
        *outId = result.id;
    }
    return result.Ok();
}

bool AddCapsule3(World3& world, BodyType type, const Transform3& transform, Real radius,
                 Real halfHeight, const Material& material, Real density = 1.0F,
                 BodyId* outId = nullptr) {
    const auto shape = MakeCapsule(radius, halfHeight);
    if (!shape.Ok()) {
        return false;
    }
    Body3Def def{};
    def.type = type;
    def.shape = shape.shape;
    def.transform = transform;
    def.density = density;
    def.material = material;
    const vectors::Body3Result result = world.AddBody(def);
    if (outId != nullptr) {
        *outId = result.id;
    }
    return result.Ok();
}

bool AddBallSocket3(World3& world, BodyId bodyA, BodyId bodyB, const Vec3& localAnchorA,
                    const Vec3& localAnchorB) {
    BallSocketJoint3Def def{};
    def.bodyA = bodyA;
    def.bodyB = bodyB;
    def.localAnchorA = localAnchorA;
    def.localAnchorB = localAnchorB;
    return world.AddBallSocketJoint(def).Ok();
}

bool BuildStack3DScene(World3& world) {
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }
    Material groundMaterial{};
    groundMaterial.friction = 0.7F;
    groundMaterial.restitution = 0.0F;
    if (!AddBox3(world, BodyType::Static, Transform3{Quat{}, Vec3{0.0F, -0.5F, 0.0F}},
                 Vec3{14.0F, 0.5F, 14.0F}, groundMaterial)) {
        return false;
    }
    Material boxMaterial{};
    boxMaterial.friction = 0.6F;
    boxMaterial.restitution = 0.0F;
    for (int i = 0; i < 10; ++i) {
        const Vec3 position{0.0F, 0.46F + static_cast<Real>(i) * 0.92F, 0.0F};
        if (!AddBox3(world, BodyType::Dynamic, Transform3{Quat{}, position},
                     Vec3{0.45F, 0.45F, 0.45F}, boxMaterial)) {
            return false;
        }
    }
    return true;
}

bool BuildPyramid3DScene(World3& world) {
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }
    Material groundMaterial{};
    groundMaterial.friction = 0.7F;
    groundMaterial.restitution = 0.0F;
    if (!AddBox3(world, BodyType::Static, Transform3{Quat{}, Vec3{0.0F, -0.5F, 0.0F}},
                 Vec3{12.0F, 0.5F, 12.0F}, groundMaterial)) {
        return false;
    }
    Material boxMaterial{};
    boxMaterial.friction = 0.6F;
    boxMaterial.restitution = 0.0F;
    constexpr int kRows = 5;
    for (int row = 0; row < kRows; ++row) {
        const int count = kRows - row;
        const Real y = 0.46F + static_cast<Real>(row) * 0.91F;
        for (int i = 0; i < count; ++i) {
            const Real x = (static_cast<Real>(i) - 0.5F * static_cast<Real>(count - 1)) * 0.94F;
            if (!AddBox3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{x, y, 0.0F}},
                         Vec3{0.45F, 0.45F, 0.45F}, boxMaterial)) {
                return false;
            }
        }
    }
    return true;
}

bool BuildRamp3DScene(World3& world) {
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    if (!AddBox3(world, BodyType::Static, Transform3{Quat{}, Vec3{0.0F, -0.5F, 0.0F}},
                 Vec3{14.0F, 0.5F, 14.0F}, floorMaterial)) {
        return false;
    }
    const Real rampAngle = -0.30F;
    const Quat rampRotation = Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, rampAngle);
    const Transform3 rampTransform{rampRotation, Vec3{0.0F, 2.0F, 0.0F}};
    Material rampMaterial{};
    rampMaterial.friction = 0.35F;
    rampMaterial.restitution = 0.15F;
    if (!AddBox3(world, BodyType::Static, rampTransform, Vec3{5.5F, 0.25F, 3.0F}, rampMaterial)) {
        return false;
    }
    Material objectMaterial{};
    objectMaterial.friction = 0.35F;
    objectMaterial.restitution = 0.15F;
    constexpr int kObjectCount = 9;
    for (int i = 0; i < kObjectCount; ++i) {
        const Real localX = -3.6F + static_cast<Real>(i) * 0.9F;
        const Real z = -0.9F + static_cast<Real>(i % 3) * 0.9F;
        if ((i % 2) == 0) {
            constexpr Real boxHalf = 0.3F;
            const Vec3 position =
                rampTransform.TransformPoint(Vec3{localX, 0.25F + boxHalf + 0.03F, z});
            if (!AddBox3(world, BodyType::Dynamic, Transform3{rampRotation, position},
                         Vec3{boxHalf, boxHalf, boxHalf}, objectMaterial)) {
                return false;
            }
        } else {
            constexpr Real sphereRadius = 0.28F;
            const Vec3 position =
                rampTransform.TransformPoint(Vec3{localX, 0.25F + sphereRadius + 0.03F, z});
            if (!AddSphere3(world, BodyType::Dynamic, Transform3{Quat{}, position}, sphereRadius,
                            objectMaterial)) {
                return false;
            }
        }
    }
    return true;
}

bool BuildRagdoll3DScene(World3& world) {
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    if (!AddBox3(world, BodyType::Static, Transform3{Quat{}, Vec3{0.0F, -0.5F, 0.0F}},
                 Vec3{10.0F, 0.5F, 10.0F}, floorMaterial)) {
        return false;
    }
    Material bodyMaterial{};
    bodyMaterial.friction = 0.5F;
    bodyMaterial.restitution = 0.05F;

    BodyId torsoId{};
    if (!AddBox3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{0.0F, 2.4F, 0.0F}},
                 Vec3{0.32F, 0.48F, 0.20F}, bodyMaterial, 1.0F, &torsoId)) {
        return false;
    }
    BodyId headId{};
    if (!AddSphere3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{0.0F, 3.12F, 0.0F}}, 0.20F,
                    bodyMaterial, 1.0F, &headId)) {
        return false;
    }
    if (!AddBallSocket3(world, torsoId, headId, Vec3{0.0F, 0.52F, 0.0F},
                        Vec3{0.0F, -0.20F, 0.0F})) {
        return false;
    }

    for (int side = -1; side <= 1; side += 2) {
        const Real x = static_cast<Real>(side) * 0.42F;
        BodyId upperArmId{};
        if (!AddCapsule3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{x, 2.44F, 0.0F}}, 0.09F,
                         0.25F, bodyMaterial, 1.0F, &upperArmId)) {
            return false;
        }
        if (!AddBallSocket3(world, torsoId, upperArmId,
                            Vec3{static_cast<Real>(side) * 0.42F, 0.38F, 0.0F},
                            Vec3{0.0F, 0.34F, 0.0F})) {
            return false;
        }
        BodyId lowerArmId{};
        if (!AddCapsule3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{x, 1.78F, 0.0F}}, 0.08F,
                         0.24F, bodyMaterial, 1.0F, &lowerArmId)) {
            return false;
        }
        if (!AddBallSocket3(world, upperArmId, lowerArmId, Vec3{0.0F, -0.34F, 0.0F},
                            Vec3{0.0F, 0.32F, 0.0F})) {
            return false;
        }
    }

    for (int side = -1; side <= 1; side += 2) {
        const Real x = static_cast<Real>(side) * 0.18F;
        BodyId upperLegId{};
        if (!AddCapsule3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{x, 1.50F, 0.0F}}, 0.12F,
                         0.30F, bodyMaterial, 1.0F, &upperLegId)) {
            return false;
        }
        if (!AddBallSocket3(world, torsoId, upperLegId,
                            Vec3{static_cast<Real>(side) * 0.18F, -0.48F, 0.0F},
                            Vec3{0.0F, 0.42F, 0.0F})) {
            return false;
        }
        BodyId lowerLegId{};
        if (!AddCapsule3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{x, 0.70F, 0.0F}}, 0.10F,
                         0.28F, bodyMaterial, 1.0F, &lowerLegId)) {
            return false;
        }
        if (!AddBallSocket3(world, upperLegId, lowerLegId, Vec3{0.0F, -0.42F, 0.0F},
                            Vec3{0.0F, 0.38F, 0.0F})) {
            return false;
        }
    }
    return true;
}

bool BuildHingeMotor3DScene(World3& world) {
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }
    Material groundMaterial{};
    groundMaterial.friction = 0.6F;
    groundMaterial.restitution = 0.0F;
    if (!AddBox3(world, BodyType::Static, Transform3{Quat{}, Vec3{0.0F, -0.5F, 0.0F}},
                 Vec3{12.0F, 0.5F, 12.0F}, groundMaterial)) {
        return false;
    }
    Material armMaterial{};
    armMaterial.friction = 0.5F;
    armMaterial.restitution = 0.1F;

    // Motor-driven hinge arm spinning around the Z axis.
    BodyId motorPostId{};
    if (!AddBox3(world, BodyType::Static, Transform3{Quat{}, Vec3{-0.3F, 2.5F, 0.0F}},
                 Vec3{0.25F, 0.25F, 0.25F}, groundMaterial, 1.0F, &motorPostId)) {
        return false;
    }
    BodyId motorArmId{};
    if (!AddBox3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{1.95F, 2.5F, 0.0F}},
                 Vec3{2.0F, 0.15F, 0.15F}, armMaterial, 1.0F, &motorArmId)) {
        return false;
    }
    HingeJoint3Def motorDef{};
    motorDef.bodyA = motorPostId;
    motorDef.bodyB = motorArmId;
    motorDef.localAnchorA = Vec3{0.25F, 0.0F, 0.0F};
    motorDef.localAnchorB = Vec3{-2.0F, 0.0F, 0.0F};
    motorDef.localAxisA = Vec3{0.0F, 0.0F, 1.0F};
    motorDef.enableMotor = true;
    motorDef.motorSpeed = 1.5F;
    motorDef.maxMotorTorque = 120.0F;
    if (!world.AddHingeJoint(motorDef).Ok()) {
        return false;
    }

    // Limited hinge arm with a hanging mass on its tip.
    BodyId limitPostId{};
    if (!AddBox3(world, BodyType::Static, Transform3{Quat{}, Vec3{-0.3F, 2.5F, 1.8F}},
                 Vec3{0.25F, 0.25F, 0.25F}, groundMaterial, 1.0F, &limitPostId)) {
        return false;
    }
    BodyId limitArmId{};
    if (!AddBox3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{1.45F, 2.5F, 1.8F}},
                 Vec3{1.5F, 0.15F, 0.15F}, armMaterial, 1.0F, &limitArmId)) {
        return false;
    }
    HingeJoint3Def limitDef{};
    limitDef.bodyA = limitPostId;
    limitDef.bodyB = limitArmId;
    limitDef.localAnchorA = Vec3{0.25F, 0.0F, 0.0F};
    limitDef.localAnchorB = Vec3{-1.5F, 0.0F, 0.0F};
    limitDef.localAxisA = Vec3{0.0F, 0.0F, 1.0F};
    limitDef.enableLimit = true;
    limitDef.lowerAngle = -0.6F;
    limitDef.upperAngle = 0.6F;
    if (!world.AddHingeJoint(limitDef).Ok()) {
        return false;
    }
    BodyId hangingBoxId{};
    if (!AddBox3(world, BodyType::Dynamic, Transform3{Quat{}, Vec3{2.95F, 2.25F, 1.8F}},
                 Vec3{0.20F, 0.25F, 0.20F}, armMaterial, 1.0F, &hangingBoxId)) {
        return false;
    }
    if (!AddBallSocket3(world, limitArmId, hangingBoxId, Vec3{1.5F, 0.0F, 0.0F},
                        Vec3{0.0F, 0.25F, 0.0F})) {
        return false;
    }
    return true;
}

bool BuildScene3D(World3& world, SceneKind kind) {
    switch (kind) {
    case SceneKind::Stack3D:
        return BuildStack3DScene(world);
    case SceneKind::Pyramid3D:
        return BuildPyramid3DScene(world);
    case SceneKind::Ramp3D:
        return BuildRamp3DScene(world);
    case SceneKind::Ragdoll3D:
        return BuildRagdoll3DScene(world);
    case SceneKind::HingeMotor3D:
        return BuildHingeMotor3DScene(world);
    default:
        return false;
    }
}

OrbitCamera3 SceneCamera3D(SceneKind kind) {
    OrbitCamera3 camera{};
    switch (kind) {
    case SceneKind::Stack3D:
        camera.target = Vec3{0.0F, 4.2F, 0.0F};
        camera.distance = 16.0F;
        camera.yaw = 0.65F;
        camera.pitch = 0.32F;
        break;
    case SceneKind::Pyramid3D:
        camera.target = Vec3{0.0F, 1.8F, 0.0F};
        camera.distance = 12.0F;
        camera.yaw = 0.60F;
        camera.pitch = 0.32F;
        break;
    case SceneKind::Ramp3D:
        camera.target = Vec3{0.0F, 1.8F, 0.0F};
        camera.distance = 13.0F;
        camera.yaw = 0.35F;
        camera.pitch = 0.30F;
        break;
    case SceneKind::Ragdoll3D:
        camera.target = Vec3{0.0F, 1.5F, 0.0F};
        camera.distance = 8.5F;
        camera.yaw = 0.55F;
        camera.pitch = 0.25F;
        break;
    case SceneKind::HingeMotor3D:
        camera.target = Vec3{0.8F, 2.3F, 0.8F};
        camera.distance = 11.5F;
        camera.yaw = 0.55F;
        camera.pitch = 0.30F;
        break;
    default:
        camera.target = Vec3{0.0F, 2.0F, 0.0F};
        camera.distance = 12.0F;
        camera.yaw = 0.55F;
        camera.pitch = 0.32F;
        break;
    }
    return camera;
}

Color WithAlpha(Color color, float alpha) {
    color.alpha = alpha;
    return color;
}

Color FromDebugColor(DebugColor color) {
    return Color{static_cast<float>((color >> 24U) & 0xFFU) / 255.0F,
                 static_cast<float>((color >> 16U) & 0xFFU) / 255.0F,
                 static_cast<float>((color >> 8U) & 0xFFU) / 255.0F,
                 static_cast<float>(color & 0xFFU) / 255.0F};
}

Color BodyColor3(const Body3& body) {
    if (body.type == BodyType::Static) {
        return Color{0.42F, 0.48F, 0.57F, 1.0F};
    }
    if (body.type == BodyType::Kinematic) {
        return Color{0.68F, 0.45F, 0.92F, 1.0F};
    }
    if (!body.awake) {
        return Color{0.40F, 0.47F, 0.54F, 1.0F};
    }
    const float restitution = std::clamp(body.material.restitution, 0.0F, 1.0F);
    return Color{0.40F + 0.55F * restitution, 0.80F - 0.40F * restitution,
                 0.95F - 0.70F * restitution, 1.0F};
}

bool IsFiniteBody3(const Body3& body) {
    const Quat& rotation = body.transform.Rotation();
    const Vec3& translation = body.transform.Translation();
    return std::isfinite(translation.x) && std::isfinite(translation.y) &&
           std::isfinite(translation.z) && std::isfinite(rotation.w) && std::isfinite(rotation.x) &&
           std::isfinite(rotation.y) && std::isfinite(rotation.z) &&
           std::isfinite(body.linearVelocity.x) && std::isfinite(body.linearVelocity.y) &&
           std::isfinite(body.linearVelocity.z) && std::isfinite(body.angularVelocity.x) &&
           std::isfinite(body.angularVelocity.y) && std::isfinite(body.angularVelocity.z);
}

struct DebugDraw3Target {
    Renderer3D* renderer = nullptr;
};

void DrawDebugLine3(void* userData, const Vec3& from, const Vec3& to, DebugColor color) {
    static_cast<DebugDraw3Target*>(userData)->renderer->DrawLine(from, to, FromDebugColor(color));
}

void DrawDebugPoint3(void* userData, const Vec3& position, Real size, DebugColor color) {
    static_cast<DebugDraw3Target*>(userData)->renderer->DrawCross(position, size,
                                                                  FromDebugColor(color));
}

void DrawWorld3(Renderer3D& renderer, const World3& world, SceneKind kind, float aspect,
                bool showAabbs, bool showContacts) {
    renderer.Begin(SceneCamera3D(kind), aspect);
    for (const Body3& body : world.Bodies()) {
        if (!body.active) {
            continue;
        }
        const Color color = BodyColor3(body);
        renderer.DrawFilledShape(body.shape, body.transform, WithAlpha(color, 0.28F));
        renderer.DrawShapeOutline(body.shape, body.transform, color);
    }
    DebugDraw3Target target{&renderer};
    DebugDraw3 draw{};
    draw.userData = &target;
    draw.line = &DrawDebugLine3;
    draw.point = &DrawDebugPoint3;
    DebugDrawOptions3 options{};
    options.shapes = false;
    options.aabbs = showAabbs;
    options.contacts = showContacts;
    options.contactNormals = showContacts;
    options.joints = true;
    options.sleepState = true;
    world.DrawDebug(draw, options);
    renderer.End();
}

void PrintUsage(const char* executable);

int Run3DInteractive(SceneKind initialScene, const char* executable) {
    if (glfwInit() == GLFW_FALSE) {
        std::fprintf(stderr, "GLFW initialization failed\n");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* window = glfwCreateWindow(kWindowWidth, kWindowHeight,
                                          "Vectors Sandbox 3D - Phase 08", nullptr, nullptr);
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

    Renderer3D renderer;
    if (!renderer.Initialize()) {
        std::fprintf(stderr, "Failed to initialize 3D renderer\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    SceneKind scene = initialScene;
    World3 world;
    if (!BuildScene3D(world, scene)) {
        std::fprintf(stderr, "Failed to build scene %s\n", SceneName(scene));
        renderer.Shutdown();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    bool paused = false;
    bool showAabbs = false;
    bool showContacts = true;
    int previousScene1Key = -1;
    int previousScene2Key = -1;
    int previousScene3Key = -1;
    int previousScene4Key = -1;
    int previousScene5Key = -1;
    int previousResetKey = -1;
    int previousPauseKey = -1;
    int previousAabbKey = -1;
    int previousContactsKey = -1;

    std::printf("Vectors Sandbox 3D - Phase 08 (OpenGL %d.%d)\n", GLAD_VERSION_MAJOR(glVersion),
                GLAD_VERSION_MINOR(glVersion));
    std::printf("Scene: %s\n", SceneName(scene));
    PrintUsage(executable);

    double previousTime = glfwGetTime();
    double accumulator = 0.0;
    double lastTitleUpdate = previousTime;
    std::uint32_t totalSteps = 0U;

    while (glfwWindowShouldClose(window) == GLFW_FALSE) {
        glfwPollEvents();
        if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) {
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
        if (keyPressed(GLFW_KEY_F1, previousScene1Key)) {
            requestedScene = SceneKind::Stack3D;
            sceneChanged = true;
        } else if (keyPressed(GLFW_KEY_F2, previousScene2Key)) {
            requestedScene = SceneKind::Pyramid3D;
            sceneChanged = true;
        } else if (keyPressed(GLFW_KEY_F3, previousScene3Key)) {
            requestedScene = SceneKind::Ramp3D;
            sceneChanged = true;
        } else if (keyPressed(GLFW_KEY_F4, previousScene4Key)) {
            requestedScene = SceneKind::Ragdoll3D;
            sceneChanged = true;
        } else if (keyPressed(GLFW_KEY_F5, previousScene5Key)) {
            requestedScene = SceneKind::HingeMotor3D;
            sceneChanged = true;
        }
        if (sceneChanged && requestedScene != scene) {
            scene = requestedScene;
            world = World3{};
            if (!BuildScene3D(world, scene)) {
                std::fprintf(stderr, "Failed to build scene %s\n", SceneName(scene));
                break;
            }
            accumulator = 0.0;
            totalSteps = 0U;
        }

        const int resetState = glfwGetKey(window, GLFW_KEY_R);
        if (resetState == GLFW_PRESS && previousResetKey != GLFW_PRESS) {
            world = World3{};
            if (!BuildScene3D(world, scene)) {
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
            DrawWorld3(renderer, world, scene, aspect, showAabbs, showContacts);
            glfwSwapBuffers(window);
        }

        if (now - lastTitleUpdate >= 0.5) {
            const WorldStats stats = world.Stats();
            char title[256] = {};
            std::snprintf(title, sizeof(title),
                          "Vectors Sandbox 3D - %s | bodies %u | contacts %u | steps %u%s",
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
        glfwCreateWindow(kSmokeWidth, kSmokeHeight, "Vectors Sandbox 3D Smoke", nullptr, nullptr);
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

    Renderer3D renderer;
    if (!renderer.Initialize()) {
        std::fprintf(stderr, "smoke: 3D renderer initialization failed\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return false;
    }

    bool success = true;
    const SceneKind scenes[] = {SceneKind::Stack3D, SceneKind::Pyramid3D, SceneKind::Ramp3D,
                                SceneKind::Ragdoll3D, SceneKind::HingeMotor3D};
    for (const SceneKind kind : scenes) {
        World3 world;
        if (!BuildScene3D(world, kind)) {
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
            for (const Body3& body : world.Bodies()) {
                if (body.active && !IsFiniteBody3(body)) {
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
            const float aspect = static_cast<float>(kSmokeWidth) / static_cast<float>(kSmokeHeight);
            DrawWorld3(renderer, world, kind, aspect, true, true);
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
    std::printf("Usage: %s [--scene <phase08_stack|phase08_pyramid|phase08_ramp|phase08_ragdoll|"
                "phase08_hinge_motor>] [--smoke]\n",
                executable);
    std::printf("Controls: F1-F5 switch scene, R reset, Space pause, B AABBs, C contacts, Esc "
                "quit.\n");
}

} // namespace

int main(int argc, char* argv[]) {
    SceneKind scene = SceneKind::Stack3D;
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

    return Run3DInteractive(scene, argv[0]);
}
