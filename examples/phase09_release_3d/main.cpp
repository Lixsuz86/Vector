#include "check_harness.hpp"
#include "performance_scenes.hpp"
#include "random_scene3d.hpp"
#include "state_hash.hpp"

#include "vectors/collision/shapes3d.hpp"
#include "vectors/dynamics/body3.hpp"
#include "vectors/dynamics/body_type.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/quat.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"
#include "vectors/world/world3.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <new>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

bool g_countAllocations = false;
std::size_t g_allocationCount = 0U;

void* AllocateRaw(std::size_t size, bool throwOnFailure) {
    if (g_countAllocations) {
        ++g_allocationCount;
    }
    void* memory = std::malloc(size == 0U ? 1U : size);
    if (memory == nullptr && throwOnFailure) {
        throw std::bad_alloc{};
    }
    return memory;
}

void* AllocateAlignedRaw(std::size_t size, std::size_t alignment, bool throwOnFailure) {
    if (g_countAllocations) {
        ++g_allocationCount;
    }
    if (alignment < sizeof(void*)) {
        alignment = sizeof(void*);
    }
    const std::size_t total = (size == 0U ? 0U : size) + alignment + sizeof(void*);
    void* raw = std::malloc(total);
    if (raw == nullptr) {
        if (throwOnFailure) {
            throw std::bad_alloc{};
        }
        return nullptr;
    }
    const std::uintptr_t base = reinterpret_cast<std::uintptr_t>(raw) + sizeof(void*);
    const std::uintptr_t aligned = (base + alignment - 1U) & ~(alignment - 1U);
    reinterpret_cast<void**>(aligned)[-1] = raw;
    return reinterpret_cast<void*>(aligned);
}

void FreeAlignedRaw(void* memory) noexcept {
    if (memory == nullptr) {
        return;
    }
    void* raw = reinterpret_cast<void**>(memory)[-1];
    std::free(raw);
}

} // namespace

void* operator new(std::size_t size) {
    return AllocateRaw(size, true);
}

void* operator new[](std::size_t size) {
    return AllocateRaw(size, true);
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    return AllocateRaw(size, false);
}

void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    return AllocateRaw(size, false);
}

void* operator new(std::size_t size, std::align_val_t alignment) {
    return AllocateAlignedRaw(size, static_cast<std::size_t>(alignment), true);
}

void* operator new[](std::size_t size, std::align_val_t alignment) {
    return AllocateAlignedRaw(size, static_cast<std::size_t>(alignment), true);
}

void* operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return AllocateAlignedRaw(size, static_cast<std::size_t>(alignment), false);
}

void* operator new[](std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return AllocateAlignedRaw(size, static_cast<std::size_t>(alignment), false);
}

void operator delete(void* memory) noexcept {
    std::free(memory);
}

void operator delete[](void* memory) noexcept {
    std::free(memory);
}

void operator delete(void* memory, std::size_t) noexcept {
    std::free(memory);
}

void operator delete[](void* memory, std::size_t) noexcept {
    std::free(memory);
}

void operator delete(void* memory, std::align_val_t) noexcept {
    FreeAlignedRaw(memory);
}

void operator delete[](void* memory, std::align_val_t) noexcept {
    FreeAlignedRaw(memory);
}

void operator delete(void* memory, std::size_t, std::align_val_t) noexcept {
    FreeAlignedRaw(memory);
}

void operator delete[](void* memory, std::size_t, std::align_val_t) noexcept {
    FreeAlignedRaw(memory);
}

namespace {

using vectors::Body3;
using vectors::Body3Def;
using vectors::Body3Result;
using vectors::BodyId;
using vectors::BodyType;
using vectors::ContactView3;
using vectors::MakeBox3;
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
using vectors::WorldStats;
using vectors::examples::BuildDenseBoxGrid3D;
using vectors::examples::BuildRandomScene3D;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DenseGrid3DOptions;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;
using vectors::examples::RandomScene3DOptions;
using vectors::examples::Skip;
using vectors::examples::WorldStateHash;

// Named tolerances and budgets for Phase 9 checks.
constexpr Real kCheckDt = 1.0F / 60.0F;
constexpr Real kCcdPositionTolerance = 5.0e-3F;      // 5 mm: sweep target overlap is 0.05 mm
constexpr Real kCcdPenetrationTolerance = 5.0e-3F;   // 5 mm: no body may pass obstacle faces
constexpr Real kCcdVelocityTolerance = 2.0e-2F;      // m/s: solver rest residual
constexpr Real kMomentumRelativeTolerance = 5.0e-2F; // 5% of initial linear momentum
constexpr Real kRelativeVelocityTolerance = 1.0e-1F; // m/s: inelastic final relative speed
constexpr int kFuzzSceneCount = 100;
constexpr int kFuzzStepsPerScene = 120;
constexpr Real kFuzzPositionBound = 100.0F; // m: finite bounded motion over 2 s
constexpr Real kFuzzSpeedBound = 100.0F;    // m/s: no velocity explosion
constexpr Real kFuzzAngularBound = 100.0F;  // rad/s: no spin explosion
constexpr int kStackBoxCount = 10;
constexpr int kStackSteps = 30 * 60;               // 30 seconds at 1/60 s
constexpr Real kStackPenetrationTolerance = 0.08F; // m: settling contact depth cap
constexpr Real kStackDriftTolerance = 0.25F;       // m: horizontal drift over 30 s
constexpr Real kStackMinimumCenterY = 0.40F;       // m: no box sinks through floor
constexpr int kZeroAllocWarmupSteps = 5;
constexpr int kZeroAllocMeasuredSteps = 300;
constexpr int kSettleLimitSteps = 30 * 60;
#ifdef VECTORS_PHASE09_ENABLE_TIMING
constexpr Real kPerf500BudgetMs = 8.0F;
constexpr Real kSleepingRatioBudget = 0.20F;
constexpr int kSleepingMeasuredSteps = 300;
using Clock = std::chrono::steady_clock;
#endif

class Checker {
public:
    bool True(std::string_view label, bool condition) {
        if (condition) {
            return true;
        }
        FailWith(std::string(label) + " evaluated false");
        return false;
    }

    bool Near(std::string_view label, Real actual, Real expected, Real tolerance) {
        if (std::fabs(actual - expected) <= tolerance) {
            return true;
        }
        FailWith(std::string(label) + ": expected " + std::to_string(expected) + ", got " +
                 std::to_string(actual));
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

bool IsFiniteVec3(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool IsFiniteBody3(const Body3& body) {
    const Quat rotation = body.transform.Rotation();
    return IsFiniteVec3(body.transform.Translation()) && std::isfinite(rotation.w) &&
           std::isfinite(rotation.x) && std::isfinite(rotation.y) && std::isfinite(rotation.z) &&
           IsFiniteVec3(body.linearVelocity) && IsFiniteVec3(body.angularVelocity);
}

bool AllBodiesFinite(const World3& world) {
    for (const Body3& body : world.Bodies()) {
        if (body.active && !IsFiniteBody3(body)) {
            return false;
        }
    }
    return true;
}

std::string FormatFixed(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

std::string HexHash(std::uint64_t value) {
    std::ostringstream stream;
    stream << "0x" << std::hex << std::setw(16) << std::setfill('0') << value;
    return stream.str();
}

std::uint64_t SceneSeed(std::uint64_t baseSeed, int index) {
    return baseSeed + static_cast<std::uint64_t>(index) * 0x9E3779B97F4A7C15ULL;
}

#ifdef VECTORS_PHASE09_ENABLE_TIMING
double ElapsedMs(Clock::time_point start, Clock::time_point end, int steps) {
    const double total = std::chrono::duration<double, std::milli>(end - start).count();
    return total / static_cast<double>(steps);
}
#endif

Shape3 SphereShape(Real radius) {
    const Shape3Result result = MakeSphere(radius);
    return result.shape;
}

Shape3 BoxShape(const Vec3& halfExtents) {
    const Shape3Result result = MakeBox3(halfExtents);
    return result.shape;
}

Material RestitutionFreeMaterial() {
    Material material{};
    material.friction = 0.0F;
    material.restitution = 0.0F;
    return material;
}

Body3Def StaticDef(const Shape3& shape, const Vec3& position, const Material& material = {},
                   const Quat& rotation = Quat{}) {
    Body3Def def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform3{rotation, position};
    def.density = 1.0F;
    def.material = material;
    return def;
}

Body3Def DynamicDef(const Shape3& shape, const Vec3& position, const Vec3& velocity,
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

CheckResult CcdBulletVsThinStaticWall(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity zeroed", world.SetGravity(Vec3{}));

    constexpr Real wallHalfWidth = 0.01F;
    constexpr Real wallHalfHeight = 2.0F;
    constexpr Real bulletRadius = 0.05F;
    constexpr Real speed = 140.0F;
    const Material material = RestitutionFreeMaterial();

    const auto wall = world.AddBody(
        StaticDef(BoxShape(Vec3{wallHalfWidth, wallHalfHeight, wallHalfHeight}), Vec3{}, material));
    const auto bullet =
        world.AddBody(DynamicDef(SphereShape(bulletRadius), Vec3{-2.0F, 0.0F, 0.0F},
                                 Vec3{speed, 0.0F, 0.0F}, MotionQuality::Continuous, material));
    check.True("static wall and bullet added", wall.Ok() && bullet.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    const Real wallLeftFace = -wallHalfWidth;
    bool finite = true;
    bool contactDetected = false;
    bool solverWorkSeen = false;
    Real closestX = 1.0e9F;
    for (int step = 0; step < 60; ++step) {
        if (!world.Step(kCheckDt)) {
            return Fail("static wall step failed at step " + std::to_string(step));
        }
        const Body3* bulletBody = world.GetBody(bullet.id);
        if (bulletBody == nullptr || !IsFiniteBody3(*bulletBody)) {
            finite = false;
            break;
        }
        const Vec3 position = bulletBody->transform.Translation();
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

    const Body3* bulletBody = world.GetBody(bullet.id);
    check.True("static wall bullet finite", finite && bulletBody != nullptr);
    if (bulletBody != nullptr) {
        check.True("static wall contact detected", contactDetected && solverWorkSeen);
        check.Near("static wall stops bullet", bulletBody->linearVelocity.x, 0.0F,
                   kCcdVelocityTolerance);
        check.Near("static wall bullet final x", bulletBody->transform.Translation().x,
                   wallLeftFace - bulletRadius, kCcdPositionTolerance);
    }
    return ExpectChecker(check, "continuous 3D bullet stops at thin static wall (min x " +
                                    FormatFixed(static_cast<double>(closestX), 5) + " m)");
}

CheckResult CcdFastBodyVsDynamicBody(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity zeroed", world.SetGravity(Vec3{}));

    constexpr Real bulletRadius = 0.1F;
    constexpr Real targetRadius = 0.2F;
    constexpr Real speed = 150.0F;
    const Material material = RestitutionFreeMaterial();

    const auto bullet =
        world.AddBody(DynamicDef(SphereShape(bulletRadius), Vec3{-2.0F, 0.0F, 0.0F},
                                 Vec3{speed, 0.0F, 0.0F}, MotionQuality::Continuous, material));
    const auto target = world.AddBody(DynamicDef(SphereShape(targetRadius), Vec3{2.0F, 0.0F, 0.0F},
                                                 Vec3{}, MotionQuality::Discrete, material));
    check.True("fast bullet and dynamic target added", bullet.Ok() && target.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    const Body3* initialBullet = world.GetBody(bullet.id);
    const Body3* initialTarget = world.GetBody(target.id);
    const Real bulletMass = initialBullet->mass;
    const Real targetMass = initialTarget->mass;
    const Real initialMomentumX = bulletMass * speed;
    const Real minimumSeparation = bulletRadius + targetRadius;

    bool finite = true;
    bool contactDetected = false;
    bool solverWorkSeen = false;
    Real minSeparation = 1.0e9F;
    for (int step = 0; step < 30; ++step) {
        if (!world.Step(kCheckDt)) {
            return Fail("dynamic target step failed at step " + std::to_string(step));
        }
        const Body3* bulletBody = world.GetBody(bullet.id);
        const Body3* targetBody = world.GetBody(target.id);
        if (bulletBody == nullptr || targetBody == nullptr || !IsFiniteBody3(*bulletBody) ||
            !IsFiniteBody3(*targetBody)) {
            finite = false;
            break;
        }
        const Vec3 separationVector =
            targetBody->transform.Translation() - bulletBody->transform.Translation();
        const Real separation = separationVector.Length();
        minSeparation = std::min(minSeparation, separation);
        if (separation < minimumSeparation - kCcdPenetrationTolerance ||
            targetBody->transform.Translation().x <= bulletBody->transform.Translation().x) {
            check.True("fast body does not tunnel through dynamic target", false);
            break;
        }
        if (!world.Contacts().empty()) {
            contactDetected = true;
        }
        if (world.Stats().contactConstraints >= 1U) {
            solverWorkSeen = true;
        }
    }

    const Body3* bulletBody = world.GetBody(bullet.id);
    const Body3* targetBody = world.GetBody(target.id);
    check.True("dynamic pair bodies finite",
               finite && bulletBody != nullptr && targetBody != nullptr);
    Real momentumError = 0.0F;
    if (bulletBody != nullptr && targetBody != nullptr) {
        const Real finalMomentumX =
            bulletMass * bulletBody->linearVelocity.x + targetMass * targetBody->linearVelocity.x;
        momentumError = std::fabs(finalMomentumX - initialMomentumX);
        const Real relativeSpeed =
            std::fabs(targetBody->linearVelocity.x - bulletBody->linearVelocity.x);
        check.True("dynamic target contact detected", contactDetected && solverWorkSeen);
        check.True("dynamic target pushed forward (" +
                       FormatFixed(static_cast<double>(targetBody->linearVelocity.x), 4) + " m/s)",
                   targetBody->linearVelocity.x > 1.0F);
        check.True("fast body momentum error " +
                       FormatFixed(static_cast<double>(momentumError), 6) + " <= 5%",
                   momentumError <= kMomentumRelativeTolerance * std::fabs(initialMomentumX));
        check.True("inelastic normal relative speed " +
                       FormatFixed(static_cast<double>(relativeSpeed), 5) + " <= 0.1 m/s",
                   relativeSpeed <= kRelativeVelocityTolerance);
        check.Near("closest approach matches contact distance", minSeparation, minimumSeparation,
                   kCcdPositionTolerance);
    }
    return ExpectChecker(
        check, "continuous 3D bullet hit dynamic target without tunneling (min separation " +
                   FormatFixed(static_cast<double>(minSeparation), 5) + " m, momentum error " +
                   FormatFixed(static_cast<double>(momentumError), 6) + " kg*m/s)");
}

CheckResult CcdFastSphereVsRotatedThinWall(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity zeroed", world.SetGravity(Vec3{}));

    constexpr Real wallHalfWidth = 0.01F;
    constexpr Real wallHalfHeight = 1.5F;
    constexpr Real sphereRadius = 0.06F;
    constexpr Real speed = 180.0F;
    const Material material = RestitutionFreeMaterial();

    const Quat rotation = Quat::FromAxisAngle(Vec3{0.2F, 1.0F, 0.35F}, 0.65F).Normalized();
    const Vec3 normal = rotation.Rotate(Vec3{1.0F, 0.0F, 0.0F});
    const Vec3 start = normal * -2.0F;

    const auto wall = world.AddBody(StaticDef(
        BoxShape(Vec3{wallHalfWidth, wallHalfHeight, wallHalfHeight}), Vec3{}, material, rotation));
    const auto bullet = world.AddBody(DynamicDef(SphereShape(sphereRadius), start, normal * speed,
                                                 MotionQuality::Continuous, material));
    check.True("rotated wall and bullet added", wall.Ok() && bullet.Ok());
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    const Real contactDistance = -wallHalfWidth - sphereRadius;
    bool finite = true;
    bool contactDetected = false;
    bool solverWorkSeen = false;
    Real maxOffset = -1.0e9F;
    for (int step = 0; step < 60; ++step) {
        if (!world.Step(kCheckDt)) {
            return Fail("rotated wall step failed at step " + std::to_string(step));
        }
        const Body3* bulletBody = world.GetBody(bullet.id);
        if (bulletBody == nullptr || !IsFiniteBody3(*bulletBody)) {
            finite = false;
            break;
        }
        const Vec3 position = bulletBody->transform.Translation();
        const Real offset = vectors::Dot(position, normal);
        maxOffset = std::max(maxOffset, offset);
        if (offset > contactDistance + kCcdPenetrationTolerance) {
            check.True("sphere never crosses rotated thin wall", false);
            break;
        }
        if (!world.Contacts().empty()) {
            contactDetected = true;
        }
        if (world.Stats().contactConstraints >= 1U) {
            solverWorkSeen = true;
        }
        if (step == 0) {
            check.Near("sphere clamped at rotated wall first contact", offset, contactDistance,
                       kCcdPositionTolerance);
        }
    }

    const Body3* bulletBody = world.GetBody(bullet.id);
    check.True("rotated wall bullet finite", finite && bulletBody != nullptr);
    if (bulletBody != nullptr) {
        check.True("rotated wall contact detected", contactDetected && solverWorkSeen);
        const Real normalSpeed = vectors::Dot(bulletBody->linearVelocity, normal);
        check.Near("rotated wall stops normal motion", normalSpeed, 0.0F, kCcdVelocityTolerance);
        check.Near("rotated wall final offset",
                   vectors::Dot(bulletBody->transform.Translation(), normal), contactDistance,
                   kCcdPositionTolerance);
    }
    return ExpectChecker(check,
                         "continuous sphere stopped by rotated thin wall (max normal offset " +
                             FormatFixed(static_cast<double>(maxOffset), 5) + " m, contact " +
                             FormatFixed(static_cast<double>(contactDistance), 5) + " m)");
}

CheckResult Fuzz100RandomScenesNoNan(const CheckContext& context) {
    Checker check;
    Real worstPosition = 0.0F;
    Real worstSpeed = 0.0F;
    Real worstAngular = 0.0F;
    int completedScenes = 0;

    RandomScene3DOptions options{};
    options.includeSensors = true;
    for (int sceneIndex = 0; sceneIndex < kFuzzSceneCount; ++sceneIndex) {
        const std::uint64_t sceneSeed = SceneSeed(context.seed, sceneIndex);
        World3 world;
        DeterministicRng rng(sceneSeed);
        if (!BuildRandomScene3D(world, rng, options)) {
            return Fail("random 3D scene " + std::to_string(sceneIndex) + " (seed " +
                        std::to_string(sceneSeed) + ") failed to build");
        }
        for (int step = 0; step < kFuzzStepsPerScene; ++step) {
            if (!world.Step(kCheckDt)) {
                return Fail("random 3D scene " + std::to_string(sceneIndex) + " (seed " +
                            std::to_string(sceneSeed) + ") failed at step " + std::to_string(step));
            }
            for (const Body3& body : world.Bodies()) {
                if (!body.active) {
                    continue;
                }
                if (!IsFiniteBody3(body)) {
                    return Fail("random 3D scene " + std::to_string(sceneIndex) + " (seed " +
                                std::to_string(sceneSeed) + ") produced non-finite state at step " +
                                std::to_string(step));
                }
                const Vec3 position = body.transform.Translation();
                const Real positionMagnitude = std::max(
                    std::fabs(position.x), std::max(std::fabs(position.y), std::fabs(position.z)));
                const Real speed = body.linearVelocity.Length();
                const Real angular = body.angularVelocity.Length();
                worstPosition = std::max(worstPosition, positionMagnitude);
                worstSpeed = std::max(worstSpeed, speed);
                worstAngular = std::max(worstAngular, angular);
                if (positionMagnitude > kFuzzPositionBound || speed > kFuzzSpeedBound ||
                    angular > kFuzzAngularBound) {
                    return Fail("random 3D scene " + std::to_string(sceneIndex) + " (seed " +
                                std::to_string(sceneSeed) + ") exceeded bounds at step " +
                                std::to_string(step));
                }
            }
        }
        ++completedScenes;
    }
    check.True("all fuzz scenes completed", completedScenes == kFuzzSceneCount);
    return ExpectChecker(
        check, std::to_string(kFuzzSceneCount) + " 3D scenes x " +
                   std::to_string(kFuzzStepsPerScene) + " steps from base seed " +
                   std::to_string(context.seed) + " stayed finite (max |pos| " +
                   FormatFixed(static_cast<double>(worstPosition), 3) + " m, max speed " +
                   FormatFixed(static_cast<double>(worstSpeed), 3) + " m/s, max angular " +
                   FormatFixed(static_cast<double>(worstAngular), 3) + " rad/s)");
}

struct ReplayResult {
    bool ok = true;
    std::uint64_t hash = 0U;
};

ReplayResult RunSeededScene3D(std::uint64_t sceneSeed, const RandomScene3DOptions& options) {
    ReplayResult result{};
    World3 world;
    DeterministicRng rng(sceneSeed);
    if (!BuildRandomScene3D(world, rng, options)) {
        result.ok = false;
        return result;
    }
    for (int step = 0; step < kFuzzStepsPerScene; ++step) {
        if (!world.Step(kCheckDt)) {
            result.ok = false;
            return result;
        }
        for (const Body3& body : world.Bodies()) {
            if (body.active && !IsFiniteBody3(body)) {
                result.ok = false;
                return result;
            }
        }
    }
    result.hash = WorldStateHash(world);
    return result;
}

CheckResult FuzzDeterminismReplay(const CheckContext& context) {
    Checker check;
    const std::uint64_t sceneSeed = SceneSeed(context.seed, 0);
    RandomScene3DOptions options{};
    options.includeSensors = true;
    const ReplayResult first = RunSeededScene3D(sceneSeed, options);
    const ReplayResult second = RunSeededScene3D(sceneSeed, options);
    check.True("first replay 3D scene finite", first.ok);
    check.True("second replay 3D scene finite", second.ok);
    check.True("replayed 3D scenes produce identical state hash", first.hash == second.hash);
    return ExpectChecker(check, "seed " + std::to_string(context.seed) + ", scene seed " +
                                    std::to_string(sceneSeed) + ", final hash " +
                                    HexHash(first.hash) + " matched on replay");
}

CheckResult Stack10BoxesStable30s(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    Material floorMaterial{};
    floorMaterial.friction = 0.6F;
    floorMaterial.restitution = 0.0F;
    Body3Def floorDef =
        StaticDef(BoxShape(Vec3{6.0F, 0.5F, 6.0F}), Vec3{0.0F, -0.5F, 0.0F}, floorMaterial);
    check.True("floor added", world.AddBody(floorDef).Ok());

    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.0F;
    const Shape3 boxShape = BoxShape(Vec3{0.45F, 0.45F, 0.45F});
    std::vector<BodyId> boxes;
    std::vector<Vec3> initialPositions;
    for (int i = 0; i < kStackBoxCount; ++i) {
        Body3Def def = DynamicDef(boxShape, Vec3{0.0F, 0.46F + static_cast<Real>(i) * 0.92F, 0.0F},
                                  Vec3{}, MotionQuality::Discrete, boxMaterial);
        const Body3Result result = world.AddBody(def);
        check.True("stack box added", result.Ok());
        if (result.Ok()) {
            boxes.push_back(result.id);
            initialPositions.push_back(def.transform.Translation());
        }
    }
    check.True("stack has 10 dynamic boxes",
               boxes.size() == static_cast<std::size_t>(kStackBoxCount));
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

    Real maxPenetration = 0.0F;
    bool allStepsOk = true;
    for (int step = 0; step < kStackSteps; ++step) {
        if (!world.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
        for (const ContactView3& contact : world.Contacts()) {
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
            }
        }
    }
    check.True("all 1800 stack steps succeeded", allStepsOk);
    check.True("stack bodies finite", AllBodiesFinite(world));
    Real maxDrift = 0.0F;
    Real minCenterY = 1.0e9F;
    Real maxSpeed = 0.0F;
    for (std::size_t i = 0U; i < boxes.size(); ++i) {
        const Body3* body = world.GetBody(boxes[i]);
        check.True("stack box alive", body != nullptr);
        if (body == nullptr) {
            continue;
        }
        const Vec3 position = body->transform.Translation();
        maxDrift = std::max(maxDrift, std::max(std::fabs(position.x - initialPositions[i].x),
                                               std::fabs(position.z - initialPositions[i].z)));
        minCenterY = std::min(minCenterY, position.y);
        maxSpeed = std::max(maxSpeed, body->linearVelocity.Length());
    }
    const WorldStats stats = world.Stats();
    check.True("max penetration " + FormatFixed(static_cast<double>(maxPenetration), 5) +
                   " m <= 0.08 m",
               maxPenetration <= kStackPenetrationTolerance);
    check.True("max horizontal drift " + FormatFixed(static_cast<double>(maxDrift), 5) +
                   " m <= 0.25 m",
               maxDrift <= kStackDriftTolerance);
    check.True("no box sinks through floor (min center y " +
                   FormatFixed(static_cast<double>(minCenterY), 4) + ")",
               minCenterY >= kStackMinimumCenterY);
    check.True("stack is asleep after 30 s (sleeping " + std::to_string(stats.sleepingBodies) +
                   ", awake " + std::to_string(stats.awakeBodies) + ")",
               stats.sleepingBodies == static_cast<std::uint32_t>(kStackBoxCount) &&
                   stats.awakeBodies == 0U);
    check.True("sleeping stack solved zero constraints", stats.solvedContactConstraints == 0U);
    return ExpectChecker(check,
                         "10 boxes stable for 30 s (max penetration " +
                             FormatFixed(static_cast<double>(maxPenetration), 5) + " m, drift " +
                             FormatFixed(static_cast<double>(maxDrift), 5) + " m, min center y " +
                             FormatFixed(static_cast<double>(minCenterY), 4) + " m, max speed " +
                             FormatFixed(static_cast<double>(maxSpeed), 5) + " m/s, sleeping " +
                             std::to_string(stats.sleepingBodies) + "/10)");
}

CheckResult SteadyStateStepZeroAllocations3D(const CheckContext&) {
    Checker check;
    World3 world;
    check.True("gravity set", world.SetGravity(Vec3{0.0F, -9.81F, 0.0F}));
    Material boxMaterial{};
    boxMaterial.friction = 0.0F;
    boxMaterial.restitution = 1.0F;
    Material wallMaterial{};
    wallMaterial.friction = 0.0F;
    wallMaterial.restitution = 1.0F;

    check.True("zero-allocation floor added",
               world
                   .AddBody(StaticDef(BoxShape(Vec3{6.0F, 0.5F, 6.0F}), Vec3{0.0F, -0.5F, 0.0F},
                                      wallMaterial))
                   .Ok());
    check.True("zero-allocation walls added",
               world.AddBody(StaticDef(BoxShape(Vec3{0.5F, 2.0F, 6.0F}), Vec3{-6.0F, 2.0F, 0.0F},
                                       wallMaterial))
                       .Ok() &&
                   world
                       .AddBody(StaticDef(BoxShape(Vec3{0.5F, 2.0F, 6.0F}), Vec3{6.0F, 2.0F, 0.0F},
                                          wallMaterial))
                       .Ok() &&
                   world
                       .AddBody(StaticDef(BoxShape(Vec3{6.0F, 2.0F, 0.5F}), Vec3{0.0F, 2.0F, -6.0F},
                                          wallMaterial))
                       .Ok() &&
                   world
                       .AddBody(StaticDef(BoxShape(Vec3{6.0F, 2.0F, 0.5F}), Vec3{0.0F, 2.0F, 6.0F},
                                          wallMaterial))
                       .Ok());
    const Shape3 boxShape = BoxShape(Vec3{0.45F, 0.45F, 0.45F});
    constexpr int kColumns = 10;
    constexpr int kRows = 10;
    constexpr int kLayers = 2;
    constexpr Real kSpacing = 0.92F;
    const Real offset = static_cast<Real>(kColumns - 1) * kSpacing * 0.5F;
    int dynamicCount = 0;
    bool boxesOk = true;
    for (int layer = 0; layer < kLayers; ++layer) {
        for (int row = 0; row < kRows; ++row) {
            for (int column = 0; column < kColumns; ++column) {
                Body3Def def = DynamicDef(boxShape,
                                          Vec3{static_cast<Real>(column) * kSpacing - offset, 0.46F,
                                               static_cast<Real>(row) * kSpacing - offset},
                                          Vec3{}, MotionQuality::Discrete, boxMaterial);
                def.linearVelocity = Vec3{((column + row + layer) % 2 == 0) ? 1.6F : -1.6F, 0.0F,
                                          ((column + layer) % 2 == 0) ? 1.1F : -1.1F};
                if (!world.AddBody(def).Ok()) {
                    boxesOk = false;
                }
                ++dynamicCount;
            }
        }
    }
    check.True("zero-allocation arena has 200 moving dynamic boxes and 5 static bodies",
               boxesOk && dynamicCount == 200 && world.BodyCount() == 205U);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
    for (int step = 0; step < kZeroAllocWarmupSteps; ++step) {
        if (!world.Step(kCheckDt)) {
            return Fail("zero-allocation 3D warmup step failed");
        }
    }
    check.True("warmed 3D scene has active contacts",
               world.Stats().contactConstraints > 0U &&
                   world.Stats().solvedContactConstraints > 0U);

    bool allStepsOk = true;
    g_allocationCount = 0U;
    g_countAllocations = true;
    for (int step = 0; step < kZeroAllocMeasuredSteps; ++step) {
        if (!world.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
    }
    g_countAllocations = false;
    const std::size_t allocationCount = g_allocationCount;
    const WorldStats stats = world.Stats();

    check.True("all measured 3D steps succeeded", allStepsOk);
    check.True("all measured 3D bodies finite", AllBodiesFinite(world));
    check.True("measured 3D window stayed active",
               stats.awakeBodies > 0U && stats.solvedContactConstraints > 0U);
    check.True("measured 3D window performed zero heap allocations (count " +
                   std::to_string(allocationCount) + ")",
               allocationCount == 0U);
    return ExpectChecker(check, std::to_string(kZeroAllocMeasuredSteps) +
                                    " active steady-state 3D steps, 0 heap allocations, " +
                                    std::to_string(stats.contactConstraints) + " contacts / " +
                                    std::to_string(stats.solvedContactConstraints) +
                                    " solved on last step");
}

CheckResult Perf500Bodies3DFinal(const CheckContext&) {
    Checker check;
    World3 world;
    DenseGrid3DOptions options{};
    check.True("500-body dense 3D scene built", BuildDenseBoxGrid3D(world, options));
    check.True("dense scene has 500 dynamic + 1 static bodies", world.BodyCount() == 501U);
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    constexpr int kWarmup = 30;
    constexpr int kMeasured = 60;
#else
    constexpr int kWarmup = 30;
    constexpr int kMeasured = 2;
#endif
    bool warmupOk = true;
    for (int step = 0; step < kWarmup; ++step) {
        if (!world.Step(kCheckDt)) {
            warmupOk = false;
            break;
        }
    }
    check.True("dense 3D warmup steps succeeded", warmupOk);
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    const auto start = Clock::now();
#endif
    bool measuredOk = true;
    for (int step = 0; step < kMeasured; ++step) {
        if (!world.Step(kCheckDt)) {
            measuredOk = false;
            break;
        }
    }
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    const auto end = Clock::now();
#endif
    check.True("measured dense 3D steps succeeded", measuredOk);
    check.True("dense 3D scene remains finite", AllBodiesFinite(world));
    const WorldStats stats = world.Stats();
    check.True("dense 3D scene stats track 501 bodies", stats.bodyCount == 501U);
    check.True("dense 3D scene solves contacts", stats.solvedContactConstraints > 0U);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    const double averageMs = ElapsedMs(start, end, kMeasured);
    if (averageMs > static_cast<double>(kPerf500BudgetMs)) {
        return Fail("500-body 3D average " + FormatFixed(averageMs, 4) +
                    " ms/step exceeds 8.0 ms/step budget");
    }
    return Pass(std::to_string(kMeasured) + " measured steps: " + FormatFixed(averageMs, 4) +
                " ms/step <= 8.0 ms/step (" + std::to_string(stats.bodyCount) + " bodies, " +
                std::to_string(stats.contactConstraints) + " contacts, " +
                std::to_string(stats.solvedContactConstraints) + " solved)");
#else
    return Skip("500-body 3D 8.0 ms/step timing budget is enforced only in Release builds");
#endif
}

CheckResult PerfResting3DLowPowerFinal(const CheckContext&) {
    Checker check;
    DenseGrid3DOptions options{};
    options.columns = 10;
    options.rows = 10;
    options.layers = 2;
    options.spacing = 0.92F;
    options.firstCenterY = 0.46F;
    options.floorFriction = 0.6F;
    const std::uint32_t dynamicCount =
        static_cast<std::uint32_t>(options.columns * options.rows * options.layers);
    World3 resting;
    check.True("resting 3D scene built", BuildDenseBoxGrid3D(resting, options));
    check.True("resting scene has 200 dynamic + 1 static bodies",
               resting.BodyCount() == dynamicCount + 1U);
    int settleSteps = 0;
    for (; settleSteps < kSettleLimitSteps; ++settleSteps) {
        if (!resting.Step(kCheckDt)) {
            return Fail("resting 3D settle step failed");
        }
        if (settleSteps > 120 && resting.Stats().awakeBodies == 0U) {
            break;
        }
    }
    if (!resting.Step(kCheckDt)) {
        return Fail("resting 3D early-exit step failed");
    }
    WorldStats sleepingStats = resting.Stats();
    check.True("resting 3D scene settles (" + std::to_string(settleSteps) + " steps)",
               sleepingStats.awakeBodies == 0U && sleepingStats.sleepingBodies == dynamicCount);
    check.True("resting 3D scene solves zero contacts",
               sleepingStats.solvedContactConstraints == 0U);
    check.True("resting 3D scene runs zero solver iterations",
               sleepingStats.solverIterations == 0U);
    check.True("resting 3D scene remains finite", AllBodiesFinite(resting));
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    constexpr int kMeasuredSleepSteps = kSleepingMeasuredSteps;
#else
    constexpr int kMeasuredSleepSteps = 5;
#endif
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    const auto sleepStart = Clock::now();
#endif
    bool sleepingStepsOk = true;
    for (int step = 0; step < kMeasuredSleepSteps; ++step) {
        if (!resting.Step(kCheckDt)) {
            sleepingStepsOk = false;
            break;
        }
    }
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    const auto sleepEnd = Clock::now();
#endif
    check.True("measured sleeping 3D steps succeeded", sleepingStepsOk);
    sleepingStats = resting.Stats();
    check.True("measured sleeping 3D steps solve zero contacts",
               sleepingStats.solvedContactConstraints == 0U);
    check.True("measured sleeping 3D steps have zero awake bodies",
               sleepingStats.awakeBodies == 0U);
    check.True("measured sleeping 3D steps run zero solver iterations",
               sleepingStats.solverIterations == 0U);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
#ifdef VECTORS_PHASE09_ENABLE_TIMING
    World3 active;
    if (!BuildDenseBoxGrid3D(active, options)) {
        return Fail("active reference 3D scene build failed");
    }
    for (int step = 0; step < 5; ++step) {
        if (!active.Step(kCheckDt)) {
            return Fail("active reference 3D warmup step failed");
        }
    }
    constexpr int kActiveMeasured = 20;
    const auto activeStart = Clock::now();
    for (int step = 0; step < kActiveMeasured; ++step) {
        if (!active.Step(kCheckDt)) {
            return Fail("active reference 3D measured step failed");
        }
    }
    const auto activeEnd = Clock::now();
    const WorldStats activeStats = active.Stats();
    if (activeStats.solvedContactConstraints == 0U) {
        return Fail("active reference 3D had no solved contacts");
    }
    const double sleepingMs = ElapsedMs(sleepStart, sleepEnd, kMeasuredSleepSteps);
    const double activeMs = ElapsedMs(activeStart, activeEnd, kActiveMeasured);
    if (activeMs <= 0.0) {
        return Fail("active reference 3D timing is non-positive");
    }
    const double ratio = sleepingMs / activeMs;
    if (ratio > static_cast<double>(kSleepingRatioBudget)) {
        return Fail("sleeping 3D average " + FormatFixed(sleepingMs, 5) +
                    " ms/step exceeds 20% of active " + FormatFixed(activeMs, 4) + " ms/step");
    }
    return Pass("sleeping " + FormatFixed(sleepingMs, 5) + " ms/step vs active " +
                FormatFixed(activeMs, 4) + " ms/step (" + FormatFixed(ratio * 100.0, 2) +
                "%), solved contacts 0, awake bodies 0 after " + std::to_string(settleSteps) +
                " settle steps");
#else
    return Skip("sleeping/active 3D timing ratio 20% is enforced only in Release builds "
                "(sleep counters passed)");
#endif
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 09 check (3D CCD, robustness and v1.0 release)", std::cout,
                    std::cerr);
    harness.AddCheck("ccd_3d_bullet_vs_thin_static_wall", &CcdBulletVsThinStaticWall);
    harness.AddCheck("ccd_3d_fast_body_vs_dynamic_body", &CcdFastBodyVsDynamicBody);
    harness.AddCheck("ccd_3d_fast_sphere_vs_rotated_thin_wall", &CcdFastSphereVsRotatedThinWall);
    harness.AddCheck("fuzz_3d_100_random_scenes_no_nan", &Fuzz100RandomScenesNoNan);
    harness.AddCheck("fuzz_3d_determinism_replay", &FuzzDeterminismReplay);
    harness.AddCheck("stack_10_boxes_3d_stable_30s", &Stack10BoxesStable30s);
    harness.AddCheck("steady_state_step_zero_allocations_3d", &SteadyStateStepZeroAllocations3D);
    harness.AddCheck("perf_500_bodies_3d_final", &Perf500Bodies3DFinal, true);
    harness.AddCheck("perf_resting_3d_low_power_final", &PerfResting3DLowPowerFinal, true);
    return harness.RunCli(argc, argv);
}
