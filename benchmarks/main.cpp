#include "performance_scenes.hpp"
#include "state_hash.hpp"

#include "vectors/collision/broadphase.hpp"
#include "vectors/collision/narrowphase.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/collision/shapes3d.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/body3.hpp"
#include "vectors/dynamics/body_type.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/quat.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/math/vec3.hpp"
#include "vectors/world/world.hpp"
#include "vectors/world/world3.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string_view>
#include <vector>

namespace {

using vectors::AABB2;
using vectors::Body;
using vectors::Body3;
using vectors::Body3Def;
using vectors::BodyDef;
using vectors::BodyType;
using vectors::Broadphase;
using vectors::Collide;
using vectors::ContactManifold;
using vectors::MakeBox;
using vectors::MakeBox3;
using vectors::MakeCircle;
using vectors::MakeSphere;
using vectors::Material;
using vectors::MotionQuality;
using vectors::PairKey;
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
using vectors::examples::BuildDenseBoxGrid2D;
using vectors::examples::BuildDenseBoxGrid3D;
using vectors::examples::BuildStack50Boxes2D;
using vectors::examples::DenseGrid3DOptions;
using vectors::examples::DenseGridOptions;

constexpr Real kFrameDt = 1.0F / 60.0F;

using Clock = std::chrono::steady_clock;

double ElapsedMs(Clock::time_point start, Clock::time_point end, int steps) {
    const double total = std::chrono::duration<double, std::milli>(end - start).count();
    return total / static_cast<double>(steps);
}

bool AllBodiesFinite(const World& world) {
    for (const Body& body : world.Bodies()) {
        if (!body.active) {
            continue;
        }
        if (!std::isfinite(body.transform.Translation().x) ||
            !std::isfinite(body.transform.Translation().y) ||
            !std::isfinite(body.transform.Rotation().Cos()) ||
            !std::isfinite(body.transform.Rotation().Sin()) ||
            !std::isfinite(body.linearVelocity.x) || !std::isfinite(body.linearVelocity.y) ||
            !std::isfinite(body.angularVelocity)) {
            return false;
        }
    }
    return true;
}

bool AllBodiesFinite3D(const World3& world) {
    for (const Body3& body : world.Bodies()) {
        if (!body.active) {
            continue;
        }
        const Quat rotation = body.transform.Rotation();
        if (!std::isfinite(body.transform.Translation().x) ||
            !std::isfinite(body.transform.Translation().y) ||
            !std::isfinite(body.transform.Translation().z) || !std::isfinite(rotation.w) ||
            !std::isfinite(rotation.x) || !std::isfinite(rotation.y) ||
            !std::isfinite(rotation.z) || !std::isfinite(body.linearVelocity.x) ||
            !std::isfinite(body.linearVelocity.y) || !std::isfinite(body.linearVelocity.z) ||
            !std::isfinite(body.angularVelocity.x) || !std::isfinite(body.angularVelocity.y) ||
            !std::isfinite(body.angularVelocity.z)) {
            return false;
        }
    }
    return true;
}

int RunDense1000() {
    World world;
    DenseGridOptions options{};
    if (!BuildDenseBoxGrid2D(world, options)) {
        std::fprintf(stderr, "dense_1000: scene build failed\n");
        return 1;
    }
    constexpr int kWarmup = 60;
    constexpr int kMeasured = 120;
    for (int i = 0; i < kWarmup; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto start = Clock::now();
    for (int i = 0; i < kMeasured; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto end = Clock::now();
    const WorldStats stats = world.Stats();
    std::printf("dense_1000_bodies: %.4f ms/step (warmup %d, measured %d, bodies %u, contacts %u, "
                "solved %u, broadphase pairs %u, solver iters %u, finite %d, hash 0x%016llx)\n",
                ElapsedMs(start, end, kMeasured), kWarmup, kMeasured, stats.bodyCount,
                stats.contactConstraints, stats.solvedContactConstraints, stats.broadphasePairs,
                stats.solverIterations, AllBodiesFinite(world) ? 1 : 0,
                static_cast<unsigned long long>(vectors::examples::WorldStateHash(world)));
    return 0;
}

int RunStack50() {
    World world;
    if (!BuildStack50Boxes2D(world)) {
        std::fprintf(stderr, "stack_50: scene build failed\n");
        return 1;
    }
    constexpr int kWarmup = 60;
    constexpr int kMeasured = 120;
    for (int i = 0; i < kWarmup; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto start = Clock::now();
    for (int i = 0; i < kMeasured; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto end = Clock::now();
    const WorldStats stats = world.Stats();
    std::printf(
        "stack_50_boxes: %.4f ms/step (warmup %d, measured %d, contacts %u, finite %d, hash "
        "0x%016llx)\n",
        ElapsedMs(start, end, kMeasured), kWarmup, kMeasured, stats.contactConstraints,
        AllBodiesFinite(world) ? 1 : 0,
        static_cast<unsigned long long>(vectors::examples::WorldStateHash(world)));
    return 0;
}

int RunResting1000() {
    World resting;
    DenseGridOptions options{};
    options.columns = 100;
    options.rows = 10;
    if (!BuildDenseBoxGrid2D(resting, options)) {
        std::fprintf(stderr, "resting_1000: scene build failed\n");
        return 1;
    }
    constexpr int kSettleLimitSteps = 30 * 60;
    int settleSteps = 0;
    for (; settleSteps < kSettleLimitSteps; ++settleSteps) {
        if (!resting.Step(kFrameDt)) {
            return 1;
        }
        if (settleSteps > 120 && resting.Stats().awakeBodies == 0U) {
            break;
        }
    }
    // Take the extra step so timing and counters come from the early-exit
    // sleeping path rather than the step that put the bodies to sleep.
    if (!resting.Step(kFrameDt)) {
        return 1;
    }
    const WorldStats sleepingStats = resting.Stats();
    constexpr int kSleepingMeasured = 300;
    const auto sleepStart = Clock::now();
    for (int i = 0; i < kSleepingMeasured; ++i) {
        if (!resting.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto sleepEnd = Clock::now();

    World active;
    if (!BuildDenseBoxGrid2D(active, options)) {
        return 1;
    }
    for (int i = 0; i < 10; ++i) {
        if (!active.Step(kFrameDt)) {
            return 1;
        }
    }
    constexpr int kActiveMeasured = 60;
    const auto activeStart = Clock::now();
    for (int i = 0; i < kActiveMeasured; ++i) {
        if (!active.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto activeEnd = Clock::now();
    const double sleepingMs = ElapsedMs(sleepStart, sleepEnd, kSleepingMeasured);
    const double activeMs = ElapsedMs(activeStart, activeEnd, kActiveMeasured);
    const WorldStats activeStats = active.Stats();
    std::printf(
        "resting_1000_bodies: %.5f ms/step sleeping vs %.4f ms/step active (%.2f%%), settle "
        "steps %d, awake %u, sleeping %u, solved %u\n",
        sleepingMs, activeMs, activeMs > 0.0 ? 100.0 * sleepingMs / activeMs : 0.0, settleSteps,
        sleepingStats.awakeBodies, sleepingStats.sleepingBodies,
        sleepingStats.solvedContactConstraints);
    (void)activeStats;
    return 0;
}

int RunBroadphase1000() {
    Broadphase broadphase;
    constexpr std::size_t kProxyCount = 1000U;
    constexpr std::size_t kIterations = 200U;
    broadphase.Reserve(kProxyCount);
    // Deterministic grid with overlapping neighborhoods.
    for (std::size_t i = 0U; i < kProxyCount; ++i) {
        const std::uint32_t id = static_cast<std::uint32_t>(i);
        const float x = static_cast<float>(i % 50U) * 0.9F;
        const float y = static_cast<float>(i / 50U) * 0.9F;
        if (!broadphase.AddProxy(id, AABB2{Vec2{x - 0.5F, y - 0.5F}, Vec2{x + 0.5F, y + 0.5F}})) {
            return 1;
        }
    }
    std::vector<PairKey> pairs;
    pairs.reserve(kProxyCount * 8U);
    const auto start = Clock::now();
    for (std::size_t i = 0U; i < kIterations; ++i) {
        broadphase.ComputePairs(pairs);
    }
    const auto end = Clock::now();
    // Also time the per-step proxy rebuild used by World::Step.
    constexpr std::size_t kRebuildIterations = 200U;
    std::vector<AABB2> aabbs(kProxyCount);
    for (std::size_t i = 0U; i < kProxyCount; ++i) {
        const float x = static_cast<float>(i % 50U) * 0.9F;
        const float y = static_cast<float>(i / 50U) * 0.9F;
        aabbs[i] = AABB2{Vec2{x - 0.5F, y - 0.5F}, Vec2{x + 0.5F, y + 0.5F}};
    }
    Broadphase rebuild;
    rebuild.Reserve(kProxyCount);
    const auto rebuildStart = Clock::now();
    for (std::size_t iteration = 0U; iteration < kRebuildIterations; ++iteration) {
        rebuild.Clear();
        for (std::size_t i = 0U; i < kProxyCount; ++i) {
            (void)rebuild.AddProxy(static_cast<std::uint32_t>(i), aabbs[i]);
        }
    }
    const auto rebuildEnd = Clock::now();
    std::printf("broadphase_1000_pairs: %.5f ms/query (%zu pairs, %zu iterations), rebuild %.5f "
                "ms/step\n",
                ElapsedMs(start, end, static_cast<int>(kIterations)), pairs.size(), kIterations,
                ElapsedMs(rebuildStart, rebuildEnd, static_cast<int>(kRebuildIterations)));
    return 0;
}

int RunNarrowphaseBoxes() {
    const Shape boxA = MakeBox(0.45F, 0.45F).shape;
    const Shape boxB = MakeBox(0.45F, 0.45F).shape;
    Transform2 transformA{Rot2{}, Vec2{0.0F, 0.0F}};
    Transform2 transformB{Rot2::FromAngle(0.05F), Vec2{0.88F, 0.01F}};
    constexpr std::size_t kIterations = 200000U;
    std::uint32_t checksum = 0U;
    const auto start = Clock::now();
    for (std::size_t i = 0U; i < kIterations; ++i) {
        const Real offset = static_cast<Real>(i % 7U) * 0.01F;
        transformB = Transform2{Rot2{}, Vec2{0.88F + offset, 0.01F}};
        const ContactManifold manifold = Collide(boxA, transformA, boxB, transformB);
        checksum += manifold.pointCount;
    }
    const auto end = Clock::now();
    std::printf("narrowphase_box_box_200k: %.5f ms/call (checksum %u)\n",
                ElapsedMs(start, end, static_cast<int>(kIterations)), checksum);
    return 0;
}

int RunBulletsCcd() {
    World world;
    (void)world.SetGravity(Vec2{0.0F, 0.0F});
    Material material{};
    material.friction = 0.3F;
    material.restitution = 0.0F;
    BodyDef divider{};
    divider.type = BodyType::Static;
    divider.shape = MakeBox(0.02F, 2.2F).shape;
    divider.transform = Transform2{Rot2{}, Vec2{0.0F, 2.3F}};
    divider.material = material;
    (void)world.AddBody(divider);
    BodyDef catcher{};
    catcher.type = BodyType::Static;
    catcher.shape = MakeBox(1.0F, 2.2F).shape;
    catcher.transform = Transform2{Rot2{}, Vec2{4.4F, 2.3F}};
    catcher.material = material;
    (void)world.AddBody(catcher);
    for (int lane = 0; lane < 3; ++lane) {
        BodyDef bullet{};
        bullet.type = BodyType::Dynamic;
        bullet.shape = MakeCircle(0.16F + static_cast<Real>(lane) * 0.02F).shape;
        bullet.transform = Transform2{Rot2{}, Vec2{-4.4F, 0.8F + static_cast<Real>(lane) * 1.5F}};
        bullet.linearVelocity = Vec2{60.0F, 0.0F};
        bullet.material = material;
        bullet.motionQuality = MotionQuality::Continuous;
        (void)world.AddBody(bullet);
    }
    constexpr int kWarmup = 20;
    constexpr int kMeasured = 120;
    for (int i = 0; i < kWarmup; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto start = Clock::now();
    for (int i = 0; i < kMeasured; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto end = Clock::now();
    const WorldStats stats = world.Stats();
    std::printf("ccd_bullets_phase05: %.5f ms/step (contacts %u, finite %d)\n",
                ElapsedMs(start, end, kMeasured), stats.contactConstraints,
                AllBodiesFinite(world) ? 1 : 0);
    return 0;
}

int RunDense500_3D() {
    World3 world;
    DenseGrid3DOptions options{};
    if (!BuildDenseBoxGrid3D(world, options)) {
        std::fprintf(stderr, "dense_500_bodies_3d: scene build failed\n");
        return 1;
    }
    constexpr int kWarmup = 30;
    constexpr int kMeasured = 60;
    for (int i = 0; i < kWarmup; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto start = Clock::now();
    for (int i = 0; i < kMeasured; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto end = Clock::now();
    const WorldStats stats = world.Stats();
    std::printf("dense_500_bodies_3d: %.4f ms/step (warmup %d, measured %d, bodies %u, contacts "
                "%u, solved %u, broadphase pairs %u, solver iters %u, finite %d, hash 0x%016llx)\n",
                ElapsedMs(start, end, kMeasured), kWarmup, kMeasured, stats.bodyCount,
                stats.contactConstraints, stats.solvedContactConstraints, stats.broadphasePairs,
                stats.solverIterations, AllBodiesFinite3D(world) ? 1 : 0,
                static_cast<unsigned long long>(vectors::examples::WorldStateHash(world)));
    return 0;
}

int RunResting200_3D() {
    DenseGrid3DOptions options{};
    options.columns = 10;
    options.rows = 10;
    options.layers = 2;
    options.spacing = 0.92F;
    options.firstCenterY = 0.46F;
    options.floorFriction = 0.6F;
    World3 resting;
    if (!BuildDenseBoxGrid3D(resting, options)) {
        std::fprintf(stderr, "resting_200_bodies_3d: scene build failed\n");
        return 1;
    }
    constexpr int kSettleLimitSteps = 30 * 60;
    int settleSteps = 0;
    for (; settleSteps < kSettleLimitSteps; ++settleSteps) {
        if (!resting.Step(kFrameDt)) {
            return 1;
        }
        if (settleSteps > 120 && resting.Stats().awakeBodies == 0U) {
            break;
        }
    }
    if (!resting.Step(kFrameDt)) {
        return 1;
    }
    const WorldStats sleepingStats = resting.Stats();
    constexpr int kSleepingMeasured = 300;
    const auto sleepStart = Clock::now();
    for (int i = 0; i < kSleepingMeasured; ++i) {
        if (!resting.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto sleepEnd = Clock::now();

    World3 active;
    if (!BuildDenseBoxGrid3D(active, options)) {
        return 1;
    }
    for (int i = 0; i < 5; ++i) {
        if (!active.Step(kFrameDt)) {
            return 1;
        }
    }
    constexpr int kActiveMeasured = 20;
    const auto activeStart = Clock::now();
    for (int i = 0; i < kActiveMeasured; ++i) {
        if (!active.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto activeEnd = Clock::now();
    const double sleepingMs = ElapsedMs(sleepStart, sleepEnd, kSleepingMeasured);
    const double activeMs = ElapsedMs(activeStart, activeEnd, kActiveMeasured);
    std::printf("resting_200_bodies_3d: %.5f ms/step sleeping vs %.4f ms/step active (%.2f%%), "
                "settle steps %d, awake %u, sleeping %u, solved %u\n",
                sleepingMs, activeMs, activeMs > 0.0 ? 100.0 * sleepingMs / activeMs : 0.0,
                settleSteps, sleepingStats.awakeBodies, sleepingStats.sleepingBodies,
                sleepingStats.solvedContactConstraints);
    return 0;
}

int RunCcdBullets3D() {
    World3 world;
    (void)world.SetGravity(Vec3{});
    Material material{};
    material.friction = 0.0F;
    material.restitution = 1.0F;
    for (const Real side : {-1.0F, 1.0F}) {
        Body3Def wall{};
        wall.type = BodyType::Static;
        wall.shape = MakeBox3(Vec3{0.01F, 2.2F, 2.2F}).shape;
        wall.transform = Transform3{Quat{}, Vec3{side * 4.0F, 2.3F, 0.0F}};
        wall.material = material;
        (void)world.AddBody(wall);
    }
    for (int lane = 0; lane < 3; ++lane) {
        Body3Def bullet{};
        bullet.type = BodyType::Dynamic;
        bullet.shape = MakeSphere(0.16F + static_cast<Real>(lane) * 0.02F).shape;
        bullet.transform =
            Transform3{Quat{}, Vec3{-1.5F, 1.0F + static_cast<Real>(lane) * 1.3F, 0.0F}};
        bullet.linearVelocity = Vec3{lane % 2 == 0 ? 120.0F : -120.0F, 0.0F, 0.0F};
        bullet.material = material;
        bullet.motionQuality = MotionQuality::Continuous;
        (void)world.AddBody(bullet);
    }
    constexpr int kWarmup = 20;
    constexpr int kMeasured = 120;
    for (int i = 0; i < kWarmup; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto start = Clock::now();
    for (int i = 0; i < kMeasured; ++i) {
        if (!world.Step(kFrameDt)) {
            return 1;
        }
    }
    const auto end = Clock::now();
    const WorldStats stats = world.Stats();
    std::printf("ccd_bullets_3d: %.5f ms/step (contacts %u, finite %d)\n",
                ElapsedMs(start, end, kMeasured), stats.contactConstraints,
                AllBodiesFinite3D(world) ? 1 : 0);
    return 0;
}

} // namespace

int main(int argc, char* argv[]) {
    std::string_view selected;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument(argv[i]);
        if (argument == "--list") {
            std::printf("dense_1000_bodies\nresting_1000_bodies\nstack_50_boxes\n"
                        "broadphase_1000_pairs\nnarrowphase_box_box_200k\nccd_bullets_phase05\n"
                        "dense_500_bodies_3d\nresting_200_bodies_3d\nccd_bullets_3d\n");
            return 0;
        }
        if (argument == "--scenario" && i + 1 < argc) {
            selected = argv[++i];
            continue;
        }
        std::fprintf(stderr, "usage: vectors_bench [--list] [--scenario <name>]\n");
        return 2;
    }

    const auto run = [selected](std::string_view name, int (*fn)()) -> int {
        if (!selected.empty() && selected != name) {
            return 0;
        }
        return fn();
    };

    int status = 0;
    status = std::max(status, run("dense_1000_bodies", &RunDense1000));
    status = std::max(status, run("resting_1000_bodies", &RunResting1000));
    status = std::max(status, run("stack_50_boxes", &RunStack50));
    status = std::max(status, run("broadphase_1000_pairs", &RunBroadphase1000));
    status = std::max(status, run("narrowphase_box_box_200k", &RunNarrowphaseBoxes));
    status = std::max(status, run("ccd_bullets_phase05", &RunBulletsCcd));
    status = std::max(status, run("dense_500_bodies_3d", &RunDense500_3D));
    status = std::max(status, run("resting_200_bodies_3d", &RunResting200_3D));
    status = std::max(status, run("ccd_bullets_3d", &RunCcdBullets3D));
    if (!selected.empty() && status == 0) {
        // Detect an unknown scenario name by checking that the requested run matched one.
        const bool known = selected == "dense_1000_bodies" || selected == "resting_1000_bodies" ||
                           selected == "stack_50_boxes" || selected == "broadphase_1000_pairs" ||
                           selected == "narrowphase_box_box_200k" ||
                           selected == "ccd_bullets_phase05" || selected == "dense_500_bodies_3d" ||
                           selected == "resting_200_bodies_3d" || selected == "ccd_bullets_3d";
        if (!known) {
            std::fprintf(stderr, "unknown scenario: %.*s\n", static_cast<int>(selected.size()),
                         selected.data());
            return 2;
        }
    }
    return status;
}
