#include "check_harness.hpp"
#include "deterministic_rng.hpp"
#include "random_scene.hpp"
#include "state_hash.hpp"

#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/world/world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using vectors::Body;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::ContactView;
using vectors::IsNearlyEqual;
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
using vectors::WorldStats;
using vectors::examples::BuildRandomScene;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;
using vectors::examples::RandomSceneOptions;
using vectors::examples::WorldStateHash;

// Named tolerances and budgets for Phase 5 checks.
constexpr Real kCheckDt = 1.0F / 60.0F;
constexpr Real kCcdPositionTolerance = 5.0E-3F;    // 5 mm: sweep target overlap is 0.05 mm
constexpr Real kCcdPenetrationTolerance = 5.0E-3F; // 5 mm: no body may pass wall faces
constexpr Real kCcdVelocityTolerance = 2.0E-2F;    // m/s: solver rest/reversal residual
constexpr Real kFuzzPositionBound = 100.0F;        // m: finite bounded motion over 2 s
constexpr Real kFuzzSpeedBound = 100.0F;           // m/s: no velocity explosion
constexpr Real kFuzzAngularBound = 100.0F;         // rad/s: no spin explosion
constexpr int kFuzzSceneCount = 200;
constexpr int kFuzzStepsPerScene = 120;
constexpr Real kStackSpeedTolerance = 5.0E-2F;       // m/s: settled 20-box stack speed
constexpr Real kStackPenetrationTolerance = 5.0E-2F; // m: maximum allowed contact depth
constexpr Real kStackDriftTolerance = 5.0E-1F;       // m: horizontal stack drift
constexpr Real kStackHeightTolerance = 5.0E-1F;      // m: top box center around y = 20 m
constexpr int kStackBoxCount = 20;
constexpr int kStackSteps = 600;

class Checker {
public:
    bool Near(std::string_view label, Real actual, Real expected, Real tolerance) {
        if (IsNearlyEqual(actual, expected, tolerance)) {
            return true;
        }
        FailWith(std::string(label) + ": expected " + std::to_string(expected) + ", got " +
                 std::to_string(actual));
        return false;
    }

    bool True(std::string_view label, bool condition) {
        if (condition) {
            return true;
        }
        FailWith(std::string(label) + " evaluated false");
        return false;
    }

    [[nodiscard]] bool Ok() const noexcept {
        return failure_.empty();
    }

    [[nodiscard]] const std::string& Failure() const noexcept {
        return failure_;
    }

private:
    void FailWith(std::string message) {
        if (failure_.empty()) {
            failure_ = std::move(message);
        }
    }

    std::string failure_;
};

CheckResult ExpectChecker(const Checker& checker, std::string detail) {
    if (!checker.Ok()) {
        return Fail(checker.Failure());
    }
    return Pass(std::move(detail));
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

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

BodyDef StaticDef(const Shape& shape, const Vec2& position, const Material& material = {}) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    def.material = material;
    return def;
}

BodyDef DynamicDef(const Shape& shape, const Vec2& position, const Vec2& velocity,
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

BodyDef KinematicDef(const Shape& shape, const Vec2& position, const Vec2& velocity,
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

Material RestitutionFreeMaterial() {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;
    return material;
}

std::string HexHash(std::uint64_t value) {
    std::ostringstream stream;
    stream << "0x" << std::hex << std::setw(16) << std::setfill('0') << value;
    return stream.str();
}

std::uint64_t SceneSeed(std::uint64_t baseSeed, int index) {
    return baseSeed + static_cast<std::uint64_t>(index) * 0x9E3779B97F4A7C15ULL;
}

CheckResult CcdBulletVsThinStaticWall(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});

    constexpr Real wallHalfWidth = 0.01F;
    constexpr Real wallHalfHeight = 2.0F;
    constexpr Real bulletRadius = 0.05F;
    constexpr Real speed = 120.0F;
    const Material material = RestitutionFreeMaterial();

    const auto wall = world.AddBody(
        StaticDef(BoxShape(wallHalfWidth, wallHalfHeight), Vec2{0.0F, 0.0F}, material));
    const auto bullet =
        world.AddBody(DynamicDef(CircleShape(bulletRadius), Vec2{-2.0F, 0.0F}, Vec2{speed, 0.0F},
                                 MotionQuality::Continuous, material));
    check.True("static wall and bullet added", wall.Ok() && bullet.Ok());

    const Real wallLeftFace = -wallHalfWidth;
    bool finite = true;
    bool contactDetected = false;
    bool solverWorkSeen = false;
    Real closestX = std::numeric_limits<Real>::max();
    for (int step = 0; step < 60; ++step) {
        check.True("static wall step succeeded", world.Step(kCheckDt));
        const Body* bulletBody = world.GetBody(bullet.id);
        if (bulletBody == nullptr || !IsFiniteBody(*bulletBody)) {
            finite = false;
            break;
        }
        const Vec2 position = bulletBody->transform.Translation();
        closestX = std::min(closestX, position.x);
        if (position.x + bulletRadius > wallLeftFace + kCcdPenetrationTolerance) {
            check.True("bullet never crosses static wall face", false);
            break;
        }
        if (!world.Contacts().empty()) {
            contactDetected = true;
        }
        if (world.Stats().contactConstraints >= 1U) {
            solverWorkSeen = true;
        }
        if (step == 0) {
            check.Near("bullet clamped at first contact", position.x, wallLeftFace - bulletRadius,
                       kCcdPositionTolerance);
        }
    }

    const Body* bulletBody = world.GetBody(bullet.id);
    check.True("static wall bullet finite", finite && bulletBody != nullptr);
    if (bulletBody != nullptr) {
        check.True("static wall contact detected", contactDetected && solverWorkSeen);
        check.Near("static wall stops bullet", bulletBody->linearVelocity.x, 0.0F,
                   kCcdVelocityTolerance);
        check.Near("static wall bullet final x", bulletBody->transform.Translation().x,
                   wallLeftFace - bulletRadius, kCcdPositionTolerance);
    }
    return ExpectChecker(check,
                         "continuous bullet stops at first contact with thin static wall (min x " +
                             std::to_string(closestX) + ")");
}

CheckResult CcdBulletVsThinKinematicWall(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});

    constexpr Real wallHalfWidth = 0.01F;
    constexpr Real wallHalfHeight = 2.0F;
    constexpr Real bulletRadius = 0.05F;
    constexpr Real bulletSpeed = 90.0F;
    constexpr Real wallSpeed = -30.0F;
    const Material material = RestitutionFreeMaterial();

    const auto wall =
        world.AddBody(KinematicDef(BoxShape(wallHalfWidth, wallHalfHeight), Vec2{0.0F, 0.0F},
                                   Vec2{wallSpeed, 0.0F}, material));
    const auto bullet =
        world.AddBody(DynamicDef(CircleShape(bulletRadius), Vec2{-1.0F, 0.0F},
                                 Vec2{bulletSpeed, 0.0F}, MotionQuality::Continuous, material));
    check.True("kinematic wall and bullet added", wall.Ok() && bullet.Ok());

    bool finite = true;
    bool contactDetected = false;
    bool solverWorkSeen = false;
    Real maxPenetration = 0.0F;
    for (int step = 0; step < 60; ++step) {
        check.True("kinematic wall step succeeded", world.Step(kCheckDt));
        const Body* bulletBody = world.GetBody(bullet.id);
        const Body* wallBody = world.GetBody(wall.id);
        if (bulletBody == nullptr || wallBody == nullptr || !IsFiniteBody(*bulletBody) ||
            !IsFiniteBody(*wallBody)) {
            finite = false;
            break;
        }
        const Real wallLeftFace = wallBody->transform.Translation().x - wallHalfWidth;
        const Real penetration =
            (bulletBody->transform.Translation().x + bulletRadius) - wallLeftFace;
        maxPenetration = std::max(maxPenetration, penetration);
        if (penetration > kCcdPenetrationTolerance) {
            check.True("bullet does not pass moving kinematic wall", false);
            break;
        }
        if (!world.Contacts().empty()) {
            contactDetected = true;
        }
        if (world.Stats().contactConstraints >= 1U) {
            solverWorkSeen = true;
        }
        if (step == 0) {
            check.Near("bullet clamped at moving wall", penetration, 0.0F, kCcdPositionTolerance);
            check.Near("kinematic wall keeps its velocity", wallBody->linearVelocity.x, wallSpeed,
                       kCcdVelocityTolerance);
        }
    }

    const Body* bulletBody = world.GetBody(bullet.id);
    const Body* wallBody = world.GetBody(wall.id);
    check.True("kinematic wall bullet finite",
               finite && bulletBody != nullptr && wallBody != nullptr);
    if (bulletBody != nullptr && wallBody != nullptr) {
        check.True("kinematic wall contact detected", contactDetected && solverWorkSeen);
        check.Near("kinematic wall carries bullet", bulletBody->linearVelocity.x, wallSpeed,
                   kCcdVelocityTolerance);
        check.Near("kinematic wall keeps velocity after contact", wallBody->linearVelocity.x,
                   wallSpeed, kCcdVelocityTolerance);
    }
    return ExpectChecker(
        check, "continuous bullet is caught by thin moving kinematic wall (max penetration " +
                   std::to_string(maxPenetration) + " m)");
}

CheckResult CcdTwoFastBodiesCollide(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});

    constexpr Real radius = 0.1F;
    constexpr Real speed = 130.0F;
    const Material material = RestitutionFreeMaterial();

    const auto bodyA =
        world.AddBody(DynamicDef(CircleShape(radius), Vec2{-2.0F, 0.0F}, Vec2{speed, 0.0F},
                                 MotionQuality::Continuous, material));
    const auto bodyB =
        world.AddBody(DynamicDef(CircleShape(radius), Vec2{2.0F, 0.0F}, Vec2{-speed, 0.0F},
                                 MotionQuality::Continuous, material));
    check.True("two fast bodies added", bodyA.Ok() && bodyB.Ok());

    bool finite = true;
    bool contactDetected = false;
    bool solverWorkSeen = false;
    Real minSeparation = std::numeric_limits<Real>::max();
    for (int step = 0; step < 30; ++step) {
        check.True("two fast bodies step succeeded", world.Step(kCheckDt));
        const Body* first = world.GetBody(bodyA.id);
        const Body* second = world.GetBody(bodyB.id);
        if (first == nullptr || second == nullptr || !IsFiniteBody(*first) ||
            !IsFiniteBody(*second)) {
            finite = false;
            break;
        }
        const Real separation =
            (second->transform.Translation() - first->transform.Translation()).Length();
        minSeparation = std::min(minSeparation, separation);
        if (separation < 2.0F * radius - kCcdPenetrationTolerance) {
            check.True("fast bodies never pass through each other", false);
            break;
        }
        if (!world.Contacts().empty()) {
            contactDetected = true;
        }
        if (world.Stats().contactConstraints >= 1U) {
            solverWorkSeen = true;
        }
    }

    const Body* first = world.GetBody(bodyA.id);
    const Body* second = world.GetBody(bodyB.id);
    check.True("two fast bodies finite", finite && first != nullptr && second != nullptr);
    if (first != nullptr && second != nullptr) {
        check.True("two fast bodies contact detected", contactDetected && solverWorkSeen);
        check.Near("first fast body stops", first->linearVelocity.x, 0.0F, kCcdVelocityTolerance);
        check.Near("second fast body stops", second->linearVelocity.x, 0.0F, kCcdVelocityTolerance);
        check.Near("fast bodies rest at contact", minSeparation, 2.0F * radius,
                   kCcdPositionTolerance);
        check.True("fast bodies keep order",
                   first->transform.Translation().x < second->transform.Translation().x);
    }
    return ExpectChecker(check,
                         "two fast continuous bodies collide without tunneling (min separation " +
                             std::to_string(minSeparation) + " m)");
}

struct BaselineResult {
    Real finalX = 0.0F;
    bool finite = true;
    bool crossedWall = false;
    bool contactDetected = false;
};

BaselineResult RunBaselineScene(MotionQuality quality) {
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    constexpr Real wallHalfWidth = 0.01F;
    constexpr Real wallHalfHeight = 2.0F;
    constexpr Real bulletRadius = 0.05F;
    const Material material = RestitutionFreeMaterial();

    const auto wall = world.AddBody(
        StaticDef(BoxShape(wallHalfWidth, wallHalfHeight), Vec2{0.0F, 0.0F}, material));
    const auto bullet = world.AddBody(DynamicDef(CircleShape(bulletRadius), Vec2{-0.5F, 0.0F},
                                                 Vec2{120.0F, 0.0F}, quality, material));
    BaselineResult result{};
    if (!wall.Ok() || !bullet.Ok()) {
        result.finite = false;
        return result;
    }
    for (int step = 0; step < 60; ++step) {
        if (!world.Step(kCheckDt)) {
            result.finite = false;
            return result;
        }
        const Body* bulletBody = world.GetBody(bullet.id);
        if (bulletBody == nullptr || !IsFiniteBody(*bulletBody)) {
            result.finite = false;
            return result;
        }
        result.finalX = bulletBody->transform.Translation().x;
        if (result.finalX > wallHalfWidth + bulletRadius) {
            result.crossedWall = true;
        }
        if (!world.Contacts().empty()) {
            result.contactDetected = true;
        }
    }
    return result;
}

CheckResult CcdImprovesOverDiscreteBaseline(const CheckContext&) {
    Checker check;
    const BaselineResult discrete = RunBaselineScene(MotionQuality::Discrete);
    const BaselineResult continuous = RunBaselineScene(MotionQuality::Continuous);
    check.True("baseline scenes finite", discrete.finite && continuous.finite);
    check.True("discrete baseline tunnels through thin wall",
               discrete.crossedWall && discrete.finalX > 0.5F);
    check.True("continuous path does not tunnel",
               !continuous.crossedWall && continuous.finalX < 0.0F);
    check.True("continuous path creates contact",
               continuous.contactDetected && !discrete.contactDetected);
    check.Near("continuous path stops at wall", continuous.finalX, -0.01F - 0.05F,
               kCcdPositionTolerance);
    return ExpectChecker(check, "same scene tunnels in Discrete (final x " +
                                    std::to_string(discrete.finalX) +
                                    " m) and is caught in Continuous (final x " +
                                    std::to_string(continuous.finalX) + " m)");
}

struct ReplayResult {
    bool ok = true;
    std::uint64_t hash = 0U;
};

ReplayResult RunSeededScene(std::uint64_t sceneSeed) {
    ReplayResult result{};
    World world;
    DeterministicRng rng(sceneSeed);
    RandomSceneOptions options{};
    if (!BuildRandomScene(world, rng, options)) {
        result.ok = false;
        return result;
    }
    for (int step = 0; step < kFuzzStepsPerScene; ++step) {
        if (!world.Step(kCheckDt)) {
            result.ok = false;
            return result;
        }
        for (const Body& body : world.Bodies()) {
            if (!body.active) {
                continue;
            }
            if (!IsFiniteBody(body)) {
                result.ok = false;
                return result;
            }
        }
    }
    result.hash = WorldStateHash(world);
    return result;
}

CheckResult DeterminismFuzzReplay(const CheckContext& context) {
    Checker check;
    const std::uint64_t sceneSeed = SceneSeed(context.seed, 0);
    const ReplayResult first = RunSeededScene(sceneSeed);
    const ReplayResult second = RunSeededScene(sceneSeed);
    check.True("first replay scene finite", first.ok);
    check.True("second replay scene finite", second.ok);
    check.True("replayed scenes produce identical state hash", first.hash == second.hash);
    return ExpectChecker(check, "seed " + std::to_string(context.seed) + ", scene seed " +
                                    std::to_string(sceneSeed) + ", final hash " +
                                    HexHash(first.hash) + " matched on replay");
}

CheckResult Fuzz200RandomScenesNoNan(const CheckContext& context) {
    Checker check;
    Real worstPosition = 0.0F;
    Real worstSpeed = 0.0F;
    Real worstAngular = 0.0F;
    int completedScenes = 0;

    RandomSceneOptions options{};
    for (int sceneIndex = 0; sceneIndex < kFuzzSceneCount; ++sceneIndex) {
        const std::uint64_t sceneSeed = SceneSeed(context.seed, sceneIndex);
        World world;
        DeterministicRng rng(sceneSeed);
        if (!BuildRandomScene(world, rng, options)) {
            return Fail("random scene " + std::to_string(sceneIndex) + " (seed " +
                        std::to_string(sceneSeed) + ") failed to build");
        }
        for (int step = 0; step < kFuzzStepsPerScene; ++step) {
            if (!world.Step(kCheckDt)) {
                return Fail("random scene " + std::to_string(sceneIndex) + " (seed " +
                            std::to_string(sceneSeed) + ") failed at step " + std::to_string(step));
            }
            for (const Body& body : world.Bodies()) {
                if (!body.active) {
                    continue;
                }
                if (!IsFiniteBody(body)) {
                    return Fail("random scene " + std::to_string(sceneIndex) + " (seed " +
                                std::to_string(sceneSeed) + ") produced non-finite state at step " +
                                std::to_string(step));
                }
                const Vec2 position = body.transform.Translation();
                const Real positionMagnitude =
                    std::max(std::fabs(position.x), std::fabs(position.y));
                const Real speed = body.linearVelocity.Length();
                const Real angular = std::fabs(body.angularVelocity);
                worstPosition = std::max(worstPosition, positionMagnitude);
                worstSpeed = std::max(worstSpeed, speed);
                worstAngular = std::max(worstAngular, angular);
                if (positionMagnitude > kFuzzPositionBound || speed > kFuzzSpeedBound ||
                    angular > kFuzzAngularBound) {
                    return Fail("random scene " + std::to_string(sceneIndex) + " (seed " +
                                std::to_string(sceneSeed) + ") exceeded bounds at step " +
                                std::to_string(step));
                }
            }
        }
        ++completedScenes;
    }
    check.True("all fuzz scenes completed", completedScenes == kFuzzSceneCount);
    return ExpectChecker(check, std::to_string(kFuzzSceneCount) + " scenes x " +
                                    std::to_string(kFuzzStepsPerScene) + " steps from base seed " +
                                    std::to_string(context.seed) + " stayed finite (max |pos| " +
                                    std::to_string(worstPosition) + " m, max speed " +
                                    std::to_string(worstSpeed) + " m/s, max angular " +
                                    std::to_string(worstAngular) + " rad/s)");
}

CheckResult Stack20BoxesRobustness(const CheckContext&) {
    Checker check;
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    Material material{};
    material.friction = 0.5F;
    material.restitution = 0.0F;

    const auto ground = world.AddBody(StaticDef(BoxShape(10.0F, 0.5F), Vec2{0.0F, 0.0F}, material));
    check.True("stack ground added", ground.Ok());
    std::array<BodyId, kStackBoxCount> boxes{};
    for (int i = 0; i < kStackBoxCount; ++i) {
        BodyDef def = DynamicDef(BoxShape(0.5F, 0.5F), Vec2{0.0F, 1.0F + static_cast<Real>(i)},
                                 Vec2{}, MotionQuality::Discrete, material);
        const auto added = world.AddBody(def);
        check.True("stack box added", added.Ok());
        boxes[static_cast<std::size_t>(i)] = added.id;
    }

    Real maxPenetration = 0.0F;
    bool finite = true;
    for (int step = 0; step < kStackSteps; ++step) {
        if (!world.Step(kCheckDt)) {
            return Fail("20-box stack step failed");
        }
        for (const Body& body : world.Bodies()) {
            if (body.active && !IsFiniteBody(body)) {
                finite = false;
                break;
            }
        }
        if (!finite) {
            break;
        }
        for (const ContactView& contact : world.Contacts()) {
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
            }
        }
    }

    check.True("20-box stack stays finite", finite);
    if (world.Stats().sleepingBodies > 0U) {
        check.True("20-box stack wake step", world.SetBodyAwake(boxes[0], true));
        check.True("20-box stack wake step succeeded", world.Step(kCheckDt));
        maxPenetration = 0.0F;
        for (const ContactView& contact : world.Contacts()) {
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
            }
        }
    }

    Real maxVelocity = 0.0F;
    Real maxDrift = 0.0F;
    for (const BodyId id : boxes) {
        const Body* body = world.GetBody(id);
        check.True("stack box exists", body != nullptr);
        if (body == nullptr) {
            continue;
        }
        maxVelocity = std::max(maxVelocity, body->linearVelocity.Length());
        maxDrift = std::max(maxDrift, std::fabs(body->transform.Translation().x));
    }
    const Body* top = world.GetBody(boxes[kStackBoxCount - 1]);
    check.True("stack top exists", top != nullptr);
    const Real topY = top != nullptr ? top->transform.Translation().y : 0.0F;
    check.True("stack penetration bounded (" + std::to_string(maxPenetration) + " m)",
               maxPenetration <= kStackPenetrationTolerance);
    check.True("stack speed bounded (" + std::to_string(maxVelocity) + " m/s)",
               maxVelocity <= kStackSpeedTolerance);
    check.True("stack horizontal drift bounded (" + std::to_string(maxDrift) + " m)",
               maxDrift <= kStackDriftTolerance);
    check.Near("stack top height", topY, static_cast<Real>(kStackBoxCount), kStackHeightTolerance);
    const WorldStats stats = world.Stats();
    check.True("stack has contact work or all bodies sleeping",
               stats.solvedContactConstraints > 0U || stats.sleepingBodies == kStackBoxCount);
    return ExpectChecker(check, "20-box stack stayed stable for 10 s (penetration " +
                                    std::to_string(maxPenetration) + " m, speed " +
                                    std::to_string(maxVelocity) + " m/s, drift " +
                                    std::to_string(maxDrift) + " m, top y " + std::to_string(topY) +
                                    " m)");
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 05 check (2D robustness, CCD, determinism)", std::cout,
                    std::cerr);
    harness.AddCheck("ccd_bullet_vs_thin_static_wall", &CcdBulletVsThinStaticWall);
    harness.AddCheck("ccd_bullet_vs_thin_kinematic_wall", &CcdBulletVsThinKinematicWall);
    harness.AddCheck("ccd_two_fast_bodies_collide", &CcdTwoFastBodiesCollide);
    harness.AddCheck("ccd_improves_over_discrete_baseline", &CcdImprovesOverDiscreteBaseline);
    harness.AddCheck("determinism_fuzz_replay", &DeterminismFuzzReplay);
    harness.AddCheck("fuzz_200_random_scenes_no_nan", &Fuzz200RandomScenesNoNan);
    harness.AddCheck("stack_20_boxes_robustness", &Stack20BoxesRobustness);
    return harness.RunCli(argc, argv);
}
