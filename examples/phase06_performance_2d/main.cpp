#include "check_harness.hpp"
#include "deterministic_rng.hpp"
#include "performance_scenes.hpp"
#include "state_hash.hpp"

#include "vectors/collision/broadphase.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/constraints/joints.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/world/snapshot.hpp"
#include "vectors/world/world.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <new>
#include <span>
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

using vectors::AABB2;
using vectors::Body;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::Broadphase;
using vectors::ContactView;
using vectors::DistanceJointDef;
using vectors::IsNearlyEqual;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::Material;
using vectors::PairKey;
using vectors::PrismaticJointDef;
using vectors::Real;
using vectors::RevoluteJointDef;
using vectors::Rot2;
using vectors::Shape;
using vectors::SnapshotError;
using vectors::SnapshotLoadResult;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::WorldStats;
using vectors::examples::BuildDenseBoxGrid2D;
using vectors::examples::BuildStack50Boxes2D;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DenseGridOptions;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;
using vectors::examples::Skip;
using vectors::examples::WorldStateHash;

using Clock = std::chrono::steady_clock;

// Named tolerances and budgets for Phase 6 checks.
constexpr Real kCheckDt = 1.0F / 60.0F;
#ifdef VECTORS_PHASE06_ENABLE_TIMING
constexpr Real kPerfDenseBudgetMs = 4.0F;
constexpr Real kSleepingRatioBudget = 0.20F;
constexpr int kSleepingMeasuredSteps = 300;
#endif
constexpr int kZeroAllocWarmupSteps = 60;
constexpr int kZeroAllocMeasuredSteps = 300;
constexpr std::size_t kBroadphaseBodyCount = 1000U;
constexpr int kStackSteps = 600;                     // 10 seconds at 1/60 s.
constexpr Real kStackPenetrationTolerance = 5.0e-2F; // 50 mm: settling impact contact depth cap.
constexpr Real kStackDriftTolerance = 2.5e-1F;       // 250 mm: horizontal stack creep over 10 s.
constexpr Real kStackFloorPenetrationTolerance = 5.0e-2F; // 50 mm: no box sinks through floor.
constexpr int kSnapshotWarmupSteps = 90;
constexpr int kSnapshotReplaySteps = 300;
constexpr int kSettleLimitSteps = 30 * 60;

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
        if (IsNearlyEqual(actual, expected, tolerance)) {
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

bool IsFiniteVec(const Vec2& value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

bool IsFiniteBody(const Body& body) {
    return IsFiniteVec(body.transform.Translation()) &&
           std::isfinite(body.transform.Rotation().Cos()) &&
           std::isfinite(body.transform.Rotation().Sin()) && IsFiniteVec(body.linearVelocity) &&
           std::isfinite(body.angularVelocity);
}

bool AllBodiesFinite(const World& world) {
    for (const Body& body : world.Bodies()) {
        if (body.active && !IsFiniteBody(body)) {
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

#ifdef VECTORS_PHASE06_ENABLE_TIMING
double ElapsedMs(Clock::time_point start, Clock::time_point end, int steps) {
    const double total = std::chrono::duration<double, std::milli>(end - start).count();
    return total / static_cast<double>(steps);
}
#endif

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

BodyDef StaticDef(const Shape& shape, const Vec2& position, const Material& material = {},
                  bool isSensor = false) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.density = 1.0F;
    def.material = material;
    def.isSensor = isSensor;
    return def;
}

BodyDef DynamicDef(const Shape& shape, const Vec2& position, const Vec2& velocity,
                   const Material& material = {}) {
    BodyDef def{};
    def.type = BodyType::Dynamic;
    def.shape = shape;
    def.transform = Transform2{Rot2{}, position};
    def.linearVelocity = velocity;
    def.density = 1.0F;
    def.material = material;
    return def;
}

bool BuildReplayScene(World& world) {
    if (!world.SetGravity(Vec2{0.0F, -9.81F})) {
        return false;
    }
    Material groundMaterial{};
    groundMaterial.friction = 0.6F;
    groundMaterial.restitution = 0.0F;
    const Shape floorShape = BoxShape(8.5F, 0.5F);
    if (!world.AddBody(StaticDef(floorShape, Vec2{0.0F, -0.5F}, groundMaterial)).Ok()) {
        return false;
    }
    for (const Real side : {-1.0F, 1.0F}) {
        if (!world.AddBody(StaticDef(BoxShape(0.5F, 6.0F), Vec2{side * 9.0F, 5.5F}, groundMaterial))
                 .Ok()) {
            return false;
        }
    }

    Material boxMaterial{};
    boxMaterial.friction = 0.5F;
    boxMaterial.restitution = 0.05F;
    const Shape stackShape = BoxShape(0.45F, 0.45F);
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 2; ++column) {
            const Vec2 position{-0.5F + static_cast<Real>(column) * 1.0F,
                                0.5F + static_cast<Real>(row) * 0.95F};
            if (!world.AddBody(DynamicDef(stackShape, position, Vec2{}, boxMaterial)).Ok()) {
                return false;
            }
        }
    }

    const Real restitutionValues[3] = {0.0F, 0.4F, 0.85F};
    for (int i = 0; i < 3; ++i) {
        Material ballMaterial{};
        ballMaterial.friction = 0.3F;
        ballMaterial.restitution = restitutionValues[i];
        const Vec2 position{-2.4F - static_cast<Real>(i) * 0.8F, 6.0F + static_cast<Real>(i)};
        if (!world
                 .AddBody(DynamicDef(CircleShape(0.25F + static_cast<Real>(i) * 0.05F), position,
                                     Vec2{}, ballMaterial))
                 .Ok()) {
            return false;
        }
    }

    Material sensorMaterial{};
    sensorMaterial.friction = 0.3F;
    sensorMaterial.restitution = 0.0F;
    if (!world.AddBody(StaticDef(BoxShape(1.4F, 0.25F), Vec2{-3.2F, 3.8F}, sensorMaterial, true))
             .Ok()) {
        return false;
    }

    const Shape anchorShape = BoxShape(0.2F, 0.2F);
    BodyId anchorId{};
    const auto anchorResult =
        world.AddBody(StaticDef(anchorShape, Vec2{-5.5F, 6.0F}, groundMaterial));
    if (!anchorResult.Ok()) {
        return false;
    }
    anchorId = anchorResult.id;
    const Real rodLength = 1.5F;
    BodyId bobId{};
    const auto bobResult = world.AddBody(
        DynamicDef(CircleShape(0.35F), Vec2{-5.5F + rodLength, 6.0F}, Vec2{}, boxMaterial));
    if (!bobResult.Ok()) {
        return false;
    }
    bobId = bobResult.id;
    RevoluteJointDef revolute{};
    revolute.bodyA = anchorId;
    revolute.bodyB = bobId;
    revolute.localAnchorA = Vec2{0.0F, 0.0F};
    revolute.localAnchorB = Vec2{-rodLength, 0.0F};
    if (!world.AddRevoluteJoint(revolute).Ok()) {
        return false;
    }

    BodyId chainPrevious{};
    const auto chainAnchor =
        world.AddBody(StaticDef(anchorShape, Vec2{5.5F, 6.0F}, groundMaterial));
    if (!chainAnchor.Ok()) {
        return false;
    }
    chainPrevious = chainAnchor.id;
    const Shape linkShape = BoxShape(0.2F, 0.2F);
    for (int link = 1; link <= 3; ++link) {
        const Vec2 position{5.5F, 6.0F - 0.7F * static_cast<Real>(link)};
        const auto added = world.AddBody(DynamicDef(linkShape, position, Vec2{}, boxMaterial));
        if (!added.Ok()) {
            return false;
        }
        DistanceJointDef distance{};
        distance.bodyA = chainPrevious;
        distance.bodyB = added.id;
        distance.length = 0.7F;
        if (!world.AddDistanceJoint(distance).Ok()) {
            return false;
        }
        if (link == 3) {
            if (!world.SetLinearVelocity(added.id, Vec2{1.2F, 0.0F})) {
                return false;
            }
        }
        chainPrevious = added.id;
    }

    BodyId sliderBaseId{};
    const auto sliderBase =
        world.AddBody(StaticDef(BoxShape(0.3F, 0.3F), Vec2{3.0F, 2.6F}, groundMaterial));
    if (!sliderBase.Ok()) {
        return false;
    }
    sliderBaseId = sliderBase.id;
    BodyId sliderId{};
    const auto sliderBody =
        world.AddBody(DynamicDef(BoxShape(0.5F, 0.3F), Vec2{3.0F, 2.6F}, Vec2{}, boxMaterial));
    if (!sliderBody.Ok()) {
        return false;
    }
    sliderId = sliderBody.id;
    PrismaticJointDef prismatic{};
    prismatic.bodyA = sliderBaseId;
    prismatic.bodyB = sliderId;
    prismatic.localAxisA = Vec2{1.0F, 0.0F};
    prismatic.enableLimit = true;
    prismatic.lowerTranslation = -1.5F;
    prismatic.upperTranslation = 1.5F;
    prismatic.enableMotor = true;
    prismatic.motorSpeed = 1.2F;
    prismatic.maxMotorForce = 30.0F;
    return world.AddPrismaticJoint(prismatic).Ok();
}

CheckResult SteadyStateStepZeroAllocations(const CheckContext&) {
    Checker check;
    World world;
    DenseGridOptions options{};
    options.columns = 10;
    options.rows = 10;
    if (!check.True("dense zero-allocation scene built", BuildDenseBoxGrid2D(world, options))) {
        return Fail(check.Failure());
    }
    check.True("zero-allocation scene has 100 dynamic bodies", world.BodyCount() == 103U);
    for (int step = 0; step < kZeroAllocWarmupSteps; ++step) {
        if (!world.Step(kCheckDt)) {
            return Fail("zero-allocation warmup step failed");
        }
    }
    check.True("warmed scene has active contacts", world.Stats().contactConstraints > 0U &&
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

    check.True("all measured steps succeeded", allStepsOk);
    check.True("all measured bodies finite", AllBodiesFinite(world));
    check.True("measured window performed zero heap allocations (count " +
                   std::to_string(allocationCount) + ")",
               allocationCount == 0U);
    return ExpectChecker(check, std::to_string(kZeroAllocMeasuredSteps) +
                                    " steady-state steps, 0 heap allocations, " +
                                    std::to_string(world.Stats().contactConstraints) +
                                    " contacts on last step");
}

CheckResult BroadphaseMatchesOracle1000(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed);
    const std::size_t count = kBroadphaseBodyCount;
    std::vector<AABB2> aabbs(count);
    for (std::size_t i = 0U; i < count; ++i) {
        const Real centerX = static_cast<Real>(rng.NextUnitDouble() * 40.0 - 20.0);
        const Real centerY = static_cast<Real>(rng.NextUnitDouble() * 40.0 - 20.0);
        const Real halfWidth = 0.2F + static_cast<Real>(rng.NextUnitDouble() * 1.6);
        const Real halfHeight = 0.2F + static_cast<Real>(rng.NextUnitDouble() * 1.6);
        aabbs[i] = AABB2{Vec2{centerX - halfWidth, centerY - halfHeight},
                         Vec2{centerX + halfWidth, centerY + halfHeight}};
    }
    std::vector<std::uint32_t> insertionOrder(count);
    for (std::size_t i = 0U; i < count; ++i) {
        insertionOrder[i] = static_cast<std::uint32_t>(i);
    }
    for (std::size_t i = count; i > 1U; --i) {
        const std::size_t other = static_cast<std::size_t>(rng.NextBelow(i));
        std::swap(insertionOrder[i - 1U], insertionOrder[other]);
    }

    Broadphase broadphase;
    broadphase.Reserve(count);
    bool allAdded = true;
    for (const std::uint32_t id : insertionOrder) {
        allAdded = broadphase.AddProxy(id, aabbs[id]) && allAdded;
    }
    check.True("1000 broadphase proxies added", allAdded && broadphase.ProxyCount() == count);
    std::vector<PairKey> pairs;
    pairs.reserve(count * 16U);
    broadphase.ComputePairs(pairs);

    std::vector<PairKey> oracle;
    oracle.reserve(count * 16U);
    for (std::size_t a = 0U; a < count; ++a) {
        for (std::size_t b = a + 1U; b < count; ++b) {
            if (aabbs[a].Overlaps(aabbs[b])) {
                oracle.push_back(
                    PairKey{static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b)});
            }
        }
    }
    check.True("pair count matches brute-force oracle (" + std::to_string(pairs.size()) + " vs " +
                   std::to_string(oracle.size()) + ")",
               pairs.size() == oracle.size());
    if (pairs.size() == oracle.size()) {
        bool identical = true;
        for (std::size_t i = 0U; i < pairs.size(); ++i) {
            if (pairs[i] != oracle[i]) {
                identical = false;
                break;
            }
        }
        check.True("pair order and contents match oracle", identical);
    }

    std::vector<PairKey> repeated;
    repeated.reserve(pairs.size());
    broadphase.ComputePairs(repeated);
    check.True("repeated ComputePairs is deterministic", repeated == pairs);

    // Remove deterministic scattered proxies and compare again with the oracle.
    std::vector<std::uint8_t> removed(count, 0U);
    std::size_t removedCount = 0U;
    for (std::size_t i = 0U; i < count; i += 7U) {
        check.True("proxy removal", broadphase.RemoveProxy(static_cast<std::uint32_t>(i)));
        removed[static_cast<std::size_t>(i)] = 1U;
        ++removedCount;
    }
    check.True("remaining proxy count", broadphase.ProxyCount() == count - removedCount);
    broadphase.ComputePairs(pairs);
    oracle.clear();
    for (std::size_t a = 0U; a < count; ++a) {
        if (removed[a] != 0U) {
            continue;
        }
        for (std::size_t b = a + 1U; b < count; ++b) {
            if (removed[b] != 0U) {
                continue;
            }
            if (aabbs[a].Overlaps(aabbs[b])) {
                oracle.push_back(
                    PairKey{static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b)});
            }
        }
    }
    check.True("post-removal pairs match oracle", pairs == oracle);
    return ExpectChecker(check, std::to_string(oracle.size()) +
                                    " post-removal pairs matched brute-force oracle over 1000 "
                                    "shuffled proxies");
}

CheckResult Stack50BoxesStable10s(const CheckContext&) {
    Checker check;
    World world;
    if (!check.True("50-box stack scene built", BuildStack50Boxes2D(world))) {
        return Fail(check.Failure());
    }
    check.True("stack has 50 dynamic bodies + 3 static", world.BodyCount() == 53U);

    std::vector<BodyId> dynamicIds;
    std::vector<Vec2> initialPositions;
    for (const Body& body : world.Bodies()) {
        if (body.active && body.type == BodyType::Dynamic) {
            dynamicIds.push_back(body.id);
            initialPositions.push_back(body.transform.Translation());
        }
    }
    check.True("stack tracks 50 dynamic boxes", dynamicIds.size() == 50U);

    Real maxPenetration = 0.0F;
    bool allStepsOk = true;
    for (int step = 0; step < kStackSteps; ++step) {
        if (!world.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
        for (const ContactView& contact : world.Contacts()) {
            for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
                maxPenetration = std::max(maxPenetration, contact.manifold.points[i].penetration);
            }
        }
    }
    check.True("all 600 stack steps succeeded", allStepsOk);
    check.True("all stack bodies finite", AllBodiesFinite(world));

    Real maxDrift = 0.0F;
    Real minCenterY = 1.0e9F;
    Real maxSpeed = 0.0F;
    for (std::size_t i = 0U; i < dynamicIds.size(); ++i) {
        const Body* body = world.GetBody(dynamicIds[i]);
        if (!check.True("dynamic box still alive", body != nullptr)) {
            continue;
        }
        const Vec2 position = body->transform.Translation();
        maxDrift = std::max(maxDrift, std::fabs(position.x - initialPositions[i].x));
        minCenterY = std::min(minCenterY, position.y);
        maxSpeed = std::max(maxSpeed, body->linearVelocity.Length());
    }
    check.True("max penetration " + std::to_string(maxPenetration) + " m <= 0.05 m",
               maxPenetration <= kStackPenetrationTolerance);
    check.True("max horizontal drift " + std::to_string(maxDrift) + " m <= 0.25 m",
               maxDrift <= kStackDriftTolerance);
    check.True("no box sinks through floor (min center y " + std::to_string(minCenterY) + ")",
               minCenterY >= 0.45F - kStackFloorPenetrationTolerance);
    return ExpectChecker(check,
                         "50 boxes stable for 10 s (max penetration " +
                             FormatFixed(static_cast<double>(maxPenetration), 6) + " m, drift " +
                             FormatFixed(static_cast<double>(maxDrift), 6) + " m, max speed " +
                             FormatFixed(static_cast<double>(maxSpeed), 6) + " m/s, min center y " +
                             FormatFixed(static_cast<double>(minCenterY), 4) + " m)");
}

CheckResult SnapshotReplayDeterministic(const CheckContext&) {
    Checker check;
    World original;
    if (!check.True("replay scene built", BuildReplayScene(original))) {
        return Fail(check.Failure());
    }
    for (int step = 0; step < kSnapshotWarmupSteps; ++step) {
        if (!original.Step(kCheckDt)) {
            return Fail("replay warmup step failed");
        }
    }
    check.True("replay scene has joints", original.JointCount() >= 5U);
    const std::vector<std::uint8_t> snapshot = original.SaveSnapshot();
    check.True("snapshot is non-empty", !snapshot.empty());
    check.True("snapshot has magic + header + checksum",
               snapshot.size() > 24U && snapshot.front() == static_cast<std::uint8_t>('V'));

    for (int step = 0; step < kSnapshotReplaySteps; ++step) {
        if (!original.Step(kCheckDt)) {
            return Fail("original continuation step failed");
        }
    }
    const std::uint64_t originalHash = WorldStateHash(original);
    const std::uint32_t originalBodyCount = original.BodyCount();
    const std::uint32_t originalJointCount = original.JointCount();

    World restored;
    DenseGridOptions rogueOptions{};
    rogueOptions.columns = 2;
    rogueOptions.rows = 2;
    (void)BuildDenseBoxGrid2D(restored, rogueOptions);
    const SnapshotLoadResult loadResult = restored.LoadSnapshot(snapshot);
    check.True(std::string("snapshot loads: ") + vectors::SnapshotErrorName(loadResult.error),
               loadResult.Ok());
    if (!loadResult.Ok()) {
        return Fail(check.Failure());
    }
    check.True("restored body count matches", restored.BodyCount() == originalBodyCount);
    check.True("restored joint count matches", restored.JointCount() == originalJointCount);
    const std::vector<std::uint8_t> resaved = restored.SaveSnapshot();
    check.True("snapshot round-trip is bit-exact (" + std::to_string(snapshot.size()) + " bytes)",
               resaved == snapshot);

    for (int step = 0; step < kSnapshotReplaySteps; ++step) {
        if (!restored.Step(kCheckDt)) {
            return Fail("restored continuation step failed");
        }
    }
    const std::uint64_t restoredHash = WorldStateHash(restored);
    check.True("restored continuation hash matches original", restoredHash == originalHash);

    // Corrupted bytes must be rejected and leave the world untouched.
    std::vector<std::uint8_t> corrupted = snapshot;
    corrupted[corrupted.size() - 12U] ^= 0x5AU;
    const std::uint64_t beforeCorruptLoad = WorldStateHash(restored);
    const SnapshotLoadResult corruptedResult = restored.LoadSnapshot(corrupted);
    check.True("corrupted snapshot rejected with InvalidData",
               corruptedResult.error == SnapshotError::InvalidData);
    check.True("failed load leaves world unchanged",
               WorldStateHash(restored) == beforeCorruptLoad &&
                   restored.BodyCount() == originalBodyCount);
    const SnapshotLoadResult truncatedResult =
        restored.LoadSnapshot(std::span<const std::uint8_t>(snapshot.data(), snapshot.size() / 2U));
    check.True("truncated snapshot rejected with TruncatedData",
               truncatedResult.error == SnapshotError::TruncatedData);
    check.True("failed truncated load leaves world unchanged",
               WorldStateHash(restored) == beforeCorruptLoad);

    std::ostringstream detail;
    detail << "snapshot " << snapshot.size() << " bytes round-tripped bit-exact; "
           << kSnapshotReplaySteps << " replay steps hash 0x" << std::hex << std::setw(16)
           << std::setfill('0') << restoredHash;
    return ExpectChecker(check, detail.str());
}

CheckResult Perf1000Bodies2D(const CheckContext&) {
    Checker check;
    World world;
    DenseGridOptions options{};
    if (!check.True("1000-body dense scene built", BuildDenseBoxGrid2D(world, options))) {
        return Fail(check.Failure());
    }
    check.True("dense scene has 1000 dynamic + 3 static bodies", world.BodyCount() == 1003U);
#ifdef VECTORS_PHASE06_ENABLE_TIMING
    constexpr int kWarmup = 60;
    constexpr int kMeasured = 120;
#else
    // Falling boxes need ~30 steps to reach the floor and build contacts.
    constexpr int kWarmup = 30;
    constexpr int kMeasured = 2;
#endif
    for (int step = 0; step < kWarmup; ++step) {
        if (!world.Step(kCheckDt)) {
            return Fail("dense perf warmup step failed");
        }
    }
#ifdef VECTORS_PHASE06_ENABLE_TIMING
    const auto start = Clock::now();
#endif
    bool allStepsOk = true;
    for (int step = 0; step < kMeasured; ++step) {
        if (!world.Step(kCheckDt)) {
            allStepsOk = false;
            break;
        }
    }
#ifdef VECTORS_PHASE06_ENABLE_TIMING
    const auto end = Clock::now();
#endif
    check.True("measured dense steps succeeded", allStepsOk);
    check.True("dense scene remains finite", AllBodiesFinite(world));
    const WorldStats stats = world.Stats();
    check.True("dense scene solves contacts", stats.solvedContactConstraints > 0U);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }
#ifdef VECTORS_PHASE06_ENABLE_TIMING
    const double averageMs = ElapsedMs(start, end, kMeasured);
    if (averageMs > static_cast<double>(kPerfDenseBudgetMs)) {
        return Fail("1000-body average " + FormatFixed(averageMs, 4) +
                    " ms/step exceeds 4.0 ms/step budget");
    }
    return Pass(std::to_string(kMeasured) + " measured steps: " + FormatFixed(averageMs, 4) +
                " ms/step <= 4.0 ms/step (" + std::to_string(stats.bodyCount) + " bodies, " +
                std::to_string(stats.contactConstraints) + " contacts, " +
                std::to_string(stats.solvedContactConstraints) + " solved)");
#else
    return Skip("1000-body 4.0 ms/step timing budget is enforced only in Release builds");
#endif
}

CheckResult PerfResting1000LowPower(const CheckContext&) {
    Checker check;
    DenseGridOptions options{};
    options.columns = 100;
    options.rows = 10;
    World resting;
    if (!check.True("resting 1000-body scene built", BuildDenseBoxGrid2D(resting, options))) {
        return Fail(check.Failure());
    }
    check.True("resting scene has 1000 dynamic + 3 static bodies", resting.BodyCount() == 1003U);
    int settleSteps = 0;
    for (; settleSteps < kSettleLimitSteps; ++settleSteps) {
        if (!resting.Step(kCheckDt)) {
            return Fail("resting settle step failed");
        }
        if (settleSteps > 120 && resting.Stats().awakeBodies == 0U) {
            break;
        }
    }
    // Run one extra step after settling so the reported stats come from the
    // early-exit sleeping path rather than the step that put the bodies to sleep.
    if (!resting.Step(kCheckDt)) {
        return Fail("resting early-exit step failed");
    }
    WorldStats sleepingStats = resting.Stats();
    check.True("resting scene settles (" + std::to_string(settleSteps) + " steps)",
               sleepingStats.awakeBodies == 0U && sleepingStats.sleepingBodies == 1000U);
    check.True("resting scene solves zero contacts", sleepingStats.solvedContactConstraints == 0U);
    check.True("resting scene runs zero solver iterations", sleepingStats.solverIterations == 0U);
    check.True("resting scene remains finite", AllBodiesFinite(resting));
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

#ifdef VECTORS_PHASE06_ENABLE_TIMING
    constexpr int kMeasuredSleepSteps = kSleepingMeasuredSteps;
#else
    constexpr int kMeasuredSleepSteps = 5;
#endif
#ifdef VECTORS_PHASE06_ENABLE_TIMING
    const auto sleepStart = Clock::now();
#endif
    bool sleepingStepsOk = true;
    for (int step = 0; step < kMeasuredSleepSteps; ++step) {
        if (!resting.Step(kCheckDt)) {
            sleepingStepsOk = false;
            break;
        }
    }
#ifdef VECTORS_PHASE06_ENABLE_TIMING
    const auto sleepEnd = Clock::now();
#endif
    check.True("measured sleeping steps succeeded", sleepingStepsOk);
    sleepingStats = resting.Stats();
    check.True("measured sleeping steps solve zero contacts",
               sleepingStats.solvedContactConstraints == 0U);
    check.True("measured sleeping steps have zero awake bodies", sleepingStats.awakeBodies == 0U);
    check.True("measured sleeping steps run zero solver iterations",
               sleepingStats.solverIterations == 0U);
    if (!check.Ok()) {
        return Fail(check.Failure());
    }

#ifdef VECTORS_PHASE06_ENABLE_TIMING
    World active;
    if (!BuildDenseBoxGrid2D(active, options)) {
        return Fail("active reference scene build failed");
    }
    for (int step = 0; step < 10; ++step) {
        if (!active.Step(kCheckDt)) {
            return Fail("active reference warmup step failed");
        }
    }
    constexpr int kActiveMeasured = 60;
    const auto activeStart = Clock::now();
    for (int step = 0; step < kActiveMeasured; ++step) {
        if (!active.Step(kCheckDt)) {
            return Fail("active reference measured step failed");
        }
    }
    const auto activeEnd = Clock::now();
    const WorldStats activeStats = active.Stats();
    if (activeStats.solvedContactConstraints == 0U) {
        return Fail("active reference had no solved contacts");
    }
    const double sleepingMs = ElapsedMs(sleepStart, sleepEnd, kMeasuredSleepSteps);
    const double activeMs = ElapsedMs(activeStart, activeEnd, kActiveMeasured);
    if (activeMs <= 0.0) {
        return Fail("active reference timing is non-positive");
    }
    const double ratio = sleepingMs / activeMs;
    if (ratio > static_cast<double>(kSleepingRatioBudget)) {
        return Fail("sleeping average " + FormatFixed(sleepingMs, 5) +
                    " ms/step exceeds 20% of active " + FormatFixed(activeMs, 4) + " ms/step");
    }
    return Pass("sleeping " + FormatFixed(sleepingMs, 5) + " ms/step vs active " +
                FormatFixed(activeMs, 4) + " ms/step (" + FormatFixed(ratio * 100.0, 2) +
                "%), solved contacts 0, awake bodies 0 after " + std::to_string(settleSteps) +
                " settle steps");
#else
    return Skip("sleeping/active timing ratio 20% is enforced only in Release builds "
                "(sleep counters passed)");
#endif
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 06 check (2D performance and production readiness)", std::cout,
                    std::cerr);
    harness.AddCheck("steady_state_step_zero_allocations", &SteadyStateStepZeroAllocations);
    harness.AddCheck("broadphase_matches_oracle_1000", &BroadphaseMatchesOracle1000);
    harness.AddCheck("stack_50_boxes_stable_10s", &Stack50BoxesStable10s);
    harness.AddCheck("snapshot_replay_deterministic", &SnapshotReplayDeterministic);
    harness.AddCheck("perf_1000_bodies_2d", &Perf1000Bodies2D, true);
    harness.AddCheck("perf_resting_1000_low_power", &PerfResting1000LowPower, true);
    return harness.RunCli(argc, argv);
}
